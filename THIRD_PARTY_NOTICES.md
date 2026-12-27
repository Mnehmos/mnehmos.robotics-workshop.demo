# Third-party materials

The Panda model in `sim/robots/panda/` is from [Google DeepMind MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
at `71f066ad0be9cd271f7ed58c030243ef157af9f4`. Its Apache-2.0 LICENSE and README are retained.
`provenance.json` hashes every downloaded file. Composition changes are documented in ADR 001.

`.specify/` infrastructure and `speckit-*` skills come from [GitHub Spec Kit v1.0.6](https://github.com/github/spec-kit/tree/v1.0.6),
licensed MIT. Its license is retained in `.specify/UPSTREAM-LICENSE`.

Original code, primitive geometry, and generated text labels use the root MIT license.
The local Bible skill adapts supplied doctrine; no unidentified upstream package is imported.

`sim/policies/unseen_arms.json` holds joint axes, joint positions, and limits measured from five
other MuJoCo Menagerie models (UR5e, UR10e, KUKA iiwa 14, Kinova Gen3, xArm7) at the revision
named in the file. It is used only to evaluate arm policies; no files from those models are included.
