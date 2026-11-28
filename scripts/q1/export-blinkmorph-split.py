#!/usr/bin/env python3
"""Export Q1 motion/H1 ONNX graphs with frozen constants and folded FiLM.

Accepts the supported BlinkMorph decoder export, not arbitrary ONNX graphs.
Validates both results against the supplied original before publishing anything.
"""
import argparse
import copy
from pathlib import Path
import shutil
import tempfile

from blinkmorph_model_tools import (
    ROLES, Source, dependencies, h1_masks, outside, parity, session, sha,
    validate_options, validate_signature, validation_options, write_json,
)


def extract(model, output):
    """Keep only ancestors of one output, including their frozen initializers."""
    needed, nodes = {output}, []
    for node in reversed(model.graph.node):
        if needed.intersection(node.output):
            nodes.append(copy.deepcopy(node))
            needed.update(node.input)
    result = copy.deepcopy(model)
    del result.graph.node[:]
    result.graph.node.extend(reversed(nodes))
    for field in ('input', 'initializer'):
        values = [copy.deepcopy(v) for v in getattr(result.graph, field) if v.name in needed]
        del getattr(result.graph, field)[:]
        getattr(result.graph, field).extend(values)
    del result.graph.value_info[:]
    outputs = [copy.deepcopy(v) for v in result.graph.output if v.name == output]
    if len(outputs) != 1:
        raise ValueError(f'Output missing from original graph: {output}')
    del result.graph.output[:]
    result.graph.output.extend(outputs)
    return result


def only(items, description):
    values = list(items)
    if len(values) != 1:
        raise ValueError(f'Unsupported decoder: expected one {description}, found {len(values)}')
    return values[0]


def gemm(node):
    _, onnx, _ = dependencies()
    attributes = {a.name: onnx.helper.get_attribute_value(a) for a in node.attribute}
    if node.op_type != 'Gemm' or len(node.input) != 3 or any(
            attributes.get(name, default) != expected for name, default, expected in
            [('transB', 0, 1), ('transA', 0, 0), ('alpha', 1., 1.), ('beta', 1., 1.)]):
        raise ValueError(f'Unsupported Gemm layout: {node.name}')


def optimize(model, constants, role):
    np, onnx, _ = dependencies()
    nh = onnx.numpy_helper
    spec = ROLES[role]
    result = extract(model, spec['output'])
    fixed = dict(constants)
    if role == 'human_h1':
        fixed.update(h1_masks())
    for item in result.graph.input:
        if item.name in fixed:
            result.graph.initializer.append(nh.from_array(fixed[item.name], item.name))
        else:
            dim = item.type.tensor_type.shape.dim[0]
            dim.ClearField('dim_param')
            dim.dim_value = 1
    inputs = [copy.deepcopy(i) for i in result.graph.input if i.name not in fixed]
    del result.graph.input[:]
    result.graph.input.extend(inputs)
    initial = {t.name: t for t in result.graph.initializer}
    remove = set()
    try:
        for index in range(4):
            prefix = f'policy.decoder.film.{index}'
            fw = nh.to_array(initial[prefix + '.weight'])
            fb = nh.to_array(initial[prefix + '.bias'])
            gamma, beta = np.split(fw @ constants['morph'] + fb, 2)
            gamma = gamma + np.float32(1)
            node = only((n for n in result.graph.node
                         if n.name == f'node_linear_{spec["first_linear"] + 2 * index}'), 'FiLM linear')
            gemm(node)
            multiply = only((n for n in result.graph.node
                             if n.op_type == 'Mul' and node.output[0] in n.input), 'FiLM multiply')
            add = only((n for n in result.graph.node
                        if n.op_type == 'Add' and multiply.output[0] in n.input), 'FiLM add')
            weight = nh.to_array(initial[node.input[1]]) * gamma[:, None]
            bias = nh.to_array(initial[node.input[2]]) * gamma + beta
            for name, values in ((node.input[1], weight), (node.input[2], bias)):
                initial[name].CopyFrom(nh.from_array(values.astype(np.float32), name))
            node.output[0] = add.output[0]
            remove.update((multiply.name, add.name))
        nodes = [copy.deepcopy(n) for n in result.graph.node if n.name not in remove]
        del result.graph.node[:]
        result.graph.node.extend(nodes)
        for layer in ('policy.decoder.net.0', 'policy.decoder.reference_head.net.0'):
            node = only((n for n in result.graph.node
                         if n.op_type == 'Gemm' and n.input[1] == layer + '.weight'), layer)
            gemm(node)
            cat = only((n for n in result.graph.node if node.input[0] in n.output), 'morph concatenation')
            axis = next((onnx.helper.get_attribute_value(a) for a in cat.attribute if a.name == 'axis'), None)
            if cat.op_type != 'Concat' or cat.input[-1] != 'expand' or axis not in (-1, 1):
                raise ValueError('Unsupported morph concatenation')
            del cat.input[-1]
            weight = nh.to_array(initial[node.input[1]]).copy()
            bias = nh.to_array(initial[node.input[2]]).copy() + weight[:, -154:] @ constants['morph']
            initial[node.input[1]].CopyFrom(nh.from_array(weight[:, :-154].copy(), node.input[1]))
            initial[node.input[2]].CopyFrom(nh.from_array(bias, node.input[2]))
    except (KeyError, IndexError) as error:
        raise ValueError(f'Unsupported BlinkMorph decoder initializer/layout: {error}') from error
    result = extract(result, spec['output'])
    onnx.checker.check_model(result)
    return result


def build(source, destination, samples=260, seed=20261115, atol=1e-4, threads=2):
    args = argparse.Namespace(samples=samples, seed=seed, atol=atol)
    validate_options(args)
    data = Source(source)
    destination = outside(destination, data.root, data.bundle)
    if destination.exists():
        raise ValueError('Destination exists; never overwrite model artifacts')
    _, onnx, _ = dependencies()
    original = session(data.model, threads)
    validate_signature(original)
    model = onnx.load(data.model)
    destination.parent.mkdir(parents=True, exist_ok=True)
    result = {'schema': 'embodied.blinkmorph.split/v1', **data.identity, 'models': {},
              'optimization': {'robot': 'q1', 'batch_size': 1, 'film_layers_folded': 4,
                               'morph_bias_layers_folded': 2, 'frozen_inputs': list(data.constants)}}
    with tempfile.TemporaryDirectory(prefix='.blinkmorph-export-', dir=destination.parent) as temporary:
        stage = Path(temporary)
        for role, spec in ROLES.items():
            graph = optimize(model, data.constants, role)
            path = stage / (role + '.onnx')
            onnx.save(graph, path)
            optimized = session(path, threads)
            validate_signature(optimized, role)
            check = parity(data, original, optimized, role, samples, seed, atol)
            description = {'file': path.name, 'sha256': sha(path), 'output': spec['output'],
                           'inputs': list(spec['inputs']), **check, 'purpose': spec['purpose'],
                           'nodes_before': len(model.graph.node), 'nodes_after': len(graph.graph.node),
                           'bytes': path.stat().st_size, 'hardware_qualified': False}
            result['models'][role] = description
            write_json(stage / (role + '.json'), description)
        data.unchanged()
        write_json(stage / 'manifest.json', result)
        # Claim a new directory exclusively. Publish manifest last, after both
        # graphs passed parity; a loader never sees a valid partial release.
        destination.mkdir()
        try:
            for path in sorted(stage.iterdir(), key=lambda p: p.name == 'manifest.json'):
                path.rename(destination / path.name)
        except BaseException:
            shutil.rmtree(destination)
            raise
    return {'manifest': str(destination / 'manifest.json'),
            'sha256': sha(destination / 'manifest.json'), 'models': result['models']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True, help='Original bundle or immutable release directory')
    parser.add_argument('--destination', type=Path, required=True, help='New directory outside the original release')
    validation_options(parser)
    args = parser.parse_args()
    try:
        result = build(args.source, args.destination, args.samples, args.seed, args.atol, args.threads)
    except Exception as error:
        parser.exit(2, f'export-blinkmorph-split: {error}\n')
    import json
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
