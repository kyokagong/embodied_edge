import pathlib, tomllib, unittest
ROOT = pathlib.Path(__file__).resolve().parents[1]
class Boundaries(unittest.TestCase):
    def test_functional_crates_and_sdk_ownership(self):
        for name in ('control-core', 'policy-runner', 'robot-runtime'):
            path = ROOT/'crates'/name/'Cargo.toml'
            self.assertTrue(path.exists(), f'missing functional crate {name}')
            data=tomllib.loads(path.read_text())
            if name != 'robot-runtime':
                self.assertFalse({'robot-runtime','r2r'} & data.get('dependencies',{}).keys())
        self.assertTrue((ROOT/'crates/robot-runtime/src/adapters/q1/sdk.rs').exists())
    def test_dependency_closure_cannot_reach_runtime_or_sdk(self):
        def visit(name, seen):
            if name in seen: return
            seen.add(name)
            path = ROOT/'crates'/name/'Cargo.toml'
            if not path.exists(): return
            deps = tomllib.loads(path.read_text()).get('dependencies',{})
            for dep in deps:
                self.assertNotIn(dep, ('robot-runtime','q1-legacy','r2r'))
                visit(dep, seen)
        for name in ('control-core','policy-runner'): visit(name,set())
    def test_operator_authority_is_control_owned(self):
        self.assertTrue((ROOT/'crates/control-core/src/session.rs').exists())
        self.assertFalse((ROOT/'crates/edge-core/src/lease.rs').exists())
    def test_mocap_default_does_not_pull_robot_policy_or_native_sdk(self):
        manifest=tomllib.loads((ROOT/'crates/mocap-service/Cargo.toml').read_text())
        self.assertEqual(manifest['features']['default'], [])
        self.assertTrue(manifest['dependencies']['libloading']['optional'])
        seen=set()
        def visit(name):
            if name in seen: return
            seen.add(name)
            path=ROOT/'crates'/name/'Cargo.toml'
            if not path.exists(): return
            for dep in tomllib.loads(path.read_text()).get('dependencies',{}):
                self.assertNotIn(dep, ('robot-runtime','q1-legacy','policy-runner','r2r','ort'))
                visit(dep)
        visit('mocap-service')
if __name__ == '__main__': unittest.main()
