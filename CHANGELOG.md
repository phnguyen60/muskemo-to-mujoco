# Release notes

## 0.1.0 · Initial alpha

- Convert global SI tables into parent-relative MJCF bodies, slides, hinges and spatial tendons.
- Check attachment positions, inertial tensors, tendon Jacobians and optional reference trajectories.
- Support optional OBJ visuals, contact markers, analytical wraps and isolated muscle pulse tests.
- Record input hashes and test coverage in a JSON audit. Separate failed models from passing output.
- Include a synthetic hinge with analytical moment arms, position targets and direction checks.

### Known limits

Tables must describe a tree. The converter does not infer unexported constraints, moving points, contact dynamics or compliant tendon behavior. Visual meshes require the global rest frame. Use only the documented fields and check the conversion against your original model.
