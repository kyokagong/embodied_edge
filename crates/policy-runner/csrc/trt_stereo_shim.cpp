// Minimal C-ABI shim wrapping TensorRT 10.x C++ runtime + CUDA runtime for Rust `policy-runner`.
// Compiled natively on Jetson Orin NX (aarch64, CUDA 12.6, TensorRT 10.7) into libx2_trt_stereo.so
// and dynamically loaded by Rust via dlopen/dlsym so the x86 cross-build container needs no CUDA SDK.

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {

class TrtSilentLogger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override {
        if (severity <= Severity::kERROR) {
            std::fprintf(stderr, "[x2-trt-stereo][ERR] %s\n", msg ? msg : "");
        }
    }
};

TrtSilentLogger g_logger;

void write_err(char* buf, size_t len, const std::string& msg) {
    if (!buf || len == 0) return;
    std::snprintf(buf, len, "%s", msg.c_str());
}

struct StereoContext {
    std::unique_ptr<nvinfer1::IRuntime> runtime;
    std::unique_ptr<nvinfer1::ICudaEngine> engine;
    std::unique_ptr<nvinfer1::IExecutionContext> context;
    cudaStream_t stream = nullptr;
    void* d_left = nullptr;
    void* d_right = nullptr;
    void* d_out = nullptr;
    std::vector<float> h_left;
    std::vector<float> h_right;
    std::string left_name = "left_image";
    std::string right_name = "right_image";
    std::string out_name = "disparity";
    int input_h = 480;
    int input_w = 736;
    size_t in_nbytes = 0;
    size_t out_nbytes = 0;
    std::mutex mu;

    ~StereoContext() {
        if (d_left) cudaFree(d_left);
        if (d_right) cudaFree(d_right);
        if (d_out) cudaFree(d_out);
        if (stream) cudaStreamDestroy(stream);
    }
};

// ImageNet RGB normalization (0..255 scale) matching NVIDIA C-Fast-FoundationStereo ONNX graph
constexpr float kMeanR = 123.675f;
constexpr float kMeanG = 116.280f;
constexpr float kMeanB = 103.530f;
constexpr float kInvStdR = 1.0f / 58.395f;
constexpr float kInvStdG = 1.0f / 57.120f;
constexpr float kInvStdB = 1.0f / 57.375f;

void bgr_u8_to_norm_nchw(const uint8_t* bgr, int h, int w, float* dst_nchw) {
    const size_t hw = static_cast<size_t>(h) * static_cast<size_t>(w);
    float* r_plane = dst_nchw;
    float* g_plane = dst_nchw + hw;
    float* b_plane = dst_nchw + 2 * hw;
    for (size_t i = 0; i < hw; ++i) {
        const size_t p = i * 3;
        const float b = static_cast<float>(bgr[p + 0]);
        const float g = static_cast<float>(bgr[p + 1]);
        const float r = static_cast<float>(bgr[p + 2]);
        r_plane[i] = (r - kMeanR) * kInvStdR;
        g_plane[i] = (g - kMeanG) * kInvStdG;
        b_plane[i] = (b - kMeanB) * kInvStdB;
    }
}

}  // namespace

extern "C" {

const char* trt_stereo_version(void) {
    return "x2-trt-stereo-shim/1.0";
}

void* trt_stereo_create(
    const char* engine_path,
    int* out_h,
    int* out_w,
    char* err_buf,
    size_t err_len
) {
    if (!engine_path || !engine_path[0]) {
        write_err(err_buf, err_len, "empty_engine_path");
        return nullptr;
    }
    try {
        std::ifstream ifs(engine_path, std::ios::binary | std::ios::ate);
        if (!ifs.is_open()) {
            write_err(err_buf, err_len, std::string("failed_to_open_engine:") + engine_path);
            return nullptr;
        }
        const std::streamsize sz = ifs.tellg();
        if (sz <= 0) {
            write_err(err_buf, err_len, "empty_engine_file");
            return nullptr;
        }
        ifs.seekg(0, std::ios::beg);
        std::vector<char> blob(static_cast<size_t>(sz));
        if (!ifs.read(blob.data(), sz)) {
            write_err(err_buf, err_len, "failed_to_read_engine_bytes");
            return nullptr;
        }

        auto ctx = std::make_unique<StereoContext>();
        ctx->runtime.reset(nvinfer1::createInferRuntime(g_logger));
        if (!ctx->runtime) {
            write_err(err_buf, err_len, "createInferRuntime_failed");
            return nullptr;
        }
        ctx->engine.reset(ctx->runtime->deserializeCudaEngine(blob.data(), blob.size()));
        if (!ctx->engine) {
            write_err(err_buf, err_len, "deserializeCudaEngine_failed");
            return nullptr;
        }
        ctx->context.reset(ctx->engine->createExecutionContext());
        if (!ctx->context) {
            write_err(err_buf, err_len, "createExecutionContext_failed");
            return nullptr;
        }

        std::vector<std::string> inputs;
        std::vector<std::string> outputs;
        const int n_io = ctx->engine->getNbIOTensors();
        for (int i = 0; i < n_io; ++i) {
            const char* name = ctx->engine->getIOTensorName(i);
            if (!name) continue;
            auto mode = ctx->engine->getTensorIOMode(name);
            if (mode == nvinfer1::TensorIOMode::kINPUT) {
                inputs.emplace_back(name);
            } else {
                outputs.emplace_back(name);
            }
        }
        if (inputs.size() < 2 || outputs.empty()) {
            write_err(err_buf, err_len, "unexpected_engine_io_tensors");
            return nullptr;
        }
        ctx->left_name = inputs[0];
        ctx->right_name = inputs[1];
        ctx->out_name = outputs[0];

        auto dims = ctx->engine->getTensorShape(ctx->left_name.c_str());
        if (dims.nbDims == 4 && dims.d[2] > 0 && dims.d[3] > 0) {
            ctx->input_h = static_cast<int>(dims.d[2]);
            ctx->input_w = static_cast<int>(dims.d[3]);
        } else {
            auto opt_dims = ctx->engine->getProfileShape(
                ctx->left_name.c_str(), 0, nvinfer1::OptProfileSelector::kOPT
            );
            if (opt_dims.nbDims == 4 && opt_dims.d[2] > 0 && opt_dims.d[3] > 0) {
                ctx->input_h = static_cast<int>(opt_dims.d[2]);
                ctx->input_w = static_cast<int>(opt_dims.d[3]);
            }
        }

        nvinfer1::Dims4 in_shape{1, 3, ctx->input_h, ctx->input_w};
        if (!ctx->context->setInputShape(ctx->left_name.c_str(), in_shape) ||
            !ctx->context->setInputShape(ctx->right_name.c_str(), in_shape)) {
            write_err(err_buf, err_len, "setInputShape_failed");
            return nullptr;
        }

        ctx->in_nbytes = static_cast<size_t>(1) * 3 * ctx->input_h * ctx->input_w * sizeof(float);
        ctx->out_nbytes = static_cast<size_t>(1) * 1 * ctx->input_h * ctx->input_w * sizeof(float);
        ctx->h_left.resize(ctx->in_nbytes / sizeof(float));
        ctx->h_right.resize(ctx->in_nbytes / sizeof(float));

        cudaError_t ce = cudaMalloc(&ctx->d_left, ctx->in_nbytes);
        if (ce != cudaSuccess) {
            write_err(err_buf, err_len, std::string("cudaMalloc_left:") + cudaGetErrorString(ce));
            return nullptr;
        }
        ce = cudaMalloc(&ctx->d_right, ctx->in_nbytes);
        if (ce != cudaSuccess) {
            write_err(err_buf, err_len, std::string("cudaMalloc_right:") + cudaGetErrorString(ce));
            return nullptr;
        }
        ce = cudaMalloc(&ctx->d_out, ctx->out_nbytes);
        if (ce != cudaSuccess) {
            write_err(err_buf, err_len, std::string("cudaMalloc_out:") + cudaGetErrorString(ce));
            return nullptr;
        }
        ce = cudaStreamCreate(&ctx->stream);
        if (ce != cudaSuccess) {
            write_err(err_buf, err_len, std::string("cudaStreamCreate:") + cudaGetErrorString(ce));
            return nullptr;
        }

        if (!ctx->context->setTensorAddress(ctx->left_name.c_str(), ctx->d_left) ||
            !ctx->context->setTensorAddress(ctx->right_name.c_str(), ctx->d_right) ||
            !ctx->context->setTensorAddress(ctx->out_name.c_str(), ctx->d_out)) {
            write_err(err_buf, err_len, "setTensorAddress_failed");
            return nullptr;
        }

        if (out_h) *out_h = ctx->input_h;
        if (out_w) *out_w = ctx->input_w;
        return static_cast<void*>(ctx.release());
    } catch (const std::exception& e) {
        write_err(err_buf, err_len, std::string("exception:") + e.what());
        return nullptr;
    } catch (...) {
        write_err(err_buf, err_len, "unknown_cpp_exception");
        return nullptr;
    }
}

int trt_stereo_infer_bgr_u8(
    void* handle,
    const uint8_t* left_bgr,
    const uint8_t* right_bgr,
    int h,
    int w,
    float* disp_out,
    double* infer_ms_out,
    char* err_buf,
    size_t err_len
) {
    if (!handle || !left_bgr || !right_bgr || !disp_out) {
        write_err(err_buf, err_len, "null_argument");
        return -1;
    }
    auto* ctx = static_cast<StereoContext*>(handle);
    std::lock_guard<std::mutex> lock(ctx->mu);
    if (h != ctx->input_h || w != ctx->input_w) {
        write_err(err_buf, err_len, "shape_mismatch");
        return -2;
    }
    const auto t0 = std::chrono::steady_clock::now();
    bgr_u8_to_norm_nchw(left_bgr, h, w, ctx->h_left.data());
    bgr_u8_to_norm_nchw(right_bgr, h, w, ctx->h_right.data());

    cudaError_t ce = cudaMemcpyAsync(ctx->d_left, ctx->h_left.data(), ctx->in_nbytes, cudaMemcpyHostToDevice, ctx->stream);
    if (ce != cudaSuccess) {
        write_err(err_buf, err_len, std::string("H2D_left:") + cudaGetErrorString(ce));
        return -3;
    }
    ce = cudaMemcpyAsync(ctx->d_right, ctx->h_right.data(), ctx->in_nbytes, cudaMemcpyHostToDevice, ctx->stream);
    if (ce != cudaSuccess) {
        write_err(err_buf, err_len, std::string("H2D_right:") + cudaGetErrorString(ce));
        return -4;
    }
    if (!ctx->context->enqueueV3(ctx->stream)) {
        write_err(err_buf, err_len, "enqueueV3_failed");
        return -5;
    }
    ce = cudaMemcpyAsync(disp_out, ctx->d_out, ctx->out_nbytes, cudaMemcpyDeviceToHost, ctx->stream);
    if (ce != cudaSuccess) {
        write_err(err_buf, err_len, std::string("D2H_out:") + cudaGetErrorString(ce));
        return -6;
    }
    ce = cudaStreamSynchronize(ctx->stream);
    if (ce != cudaSuccess) {
        write_err(err_buf, err_len, std::string("cudaStreamSynchronize:") + cudaGetErrorString(ce));
        return -7;
    }
    const auto t1 = std::chrono::steady_clock::now();
    if (infer_ms_out) {
        *infer_ms_out = std::chrono::duration<double, std::milli>(t1 - t0).count();
    }
    return 0;
}

void trt_stereo_destroy(void* handle) {
    if (!handle) return;
    auto* ctx = static_cast<StereoContext*>(handle);
    delete ctx;
}

}  // extern "C"
