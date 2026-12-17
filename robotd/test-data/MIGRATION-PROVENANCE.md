# Daemon migration fixture provenance

These files are offline fixtures only. They are not selected or installed by the daemon.
Source: immutable commit `0791fcd44f71c705dc8bb0fbcde405593b52d19b` in `Microduck-kissqy`, prefix `microduck-hd1910/firmware/`.
The code retains the source fanhao375 notices. Fixture rights remain governed by the original licenses and notices retained in `../../duck-control/tests/fixtures/migration-licenses/`, `../../policies/LICENSE` and `../../packaging/LICENSE`.

`feetech-profile.toml` is adapted from `packaging/robotd-profile.toml`: the obsolete `custom_only` key and five-key pad-only `dpad_down` entry are omitted; strict exported-model validation is implicit for Feetech. An explicit `stand_test` recovery entry makes the source daemon test overlay self-contained. Test helpers relocate absolute installed paths to pinned local fixtures. No operational configuration file is changed.

The additional sitstand model is extracted in memory from the same fixed Git blob `console/updates/Microduck-Robotd-FT6-R17.tar.gz` (34,138,802 bytes; SHA-256 `bcfd5c183c697b9c4e0fdbd563d995eda6a48331a7c49b9e76d20bd156c65cce`), exact member `Microduck-Robotd-FT6-R17/models/1c94934c6421ec72ed48079cea749668/policy.onnx`. Its SHA matches the original manifest. Sidecars are copied from fixed Git blobs, not generated. The previously imported roller/walk/pick/recovery models remain covered by the core migration provenance document.

| Destination | Bytes | SHA-256 | Source |
| --- | ---: | --- | --- |
| `robotd/test-data/joint-audit/deployment-contract.json` | 118026 | `faa53a6312e92f1e29da27325efd86d71d9a8eb34594fbec499fc42ad69e3391` | `robotd/test-data/joint-audit/deployment-contract.json` |
| `robotd/test-data/joint-audit/deployment-runtime.json` | 975 | `f8e9d7c8427ec4edb8816127e4c8716b5a301acc6d3d27af4d7c72878a0e9d3c` | `robotd/test-data/joint-audit/deployment-runtime.json` |
| `robotd/test-data/joint-audit/manifest.json` | 1857 | `e774f21b34a4507317b3b75fa6604a301ace8323331b3b45e0e7c051bc1c1f35` | `robotd/test-data/joint-audit/manifest.json` |
| `robotd/test-data/joint-audit/policy.onnx` | 793849 | `5c019c3d3d2c490947f21974f394750671b0ec7b7a2d1e36734e82c8a3c9225b` | `robotd/test-data/joint-audit/policy.onnx` |
| `robotd/test-data/joint-audit/training-request.json` | 12424 | `b167c219dfd1f3bc0635246d3956c525628afac25c7238eb0c32ec8d09bf96fa` | `robotd/test-data/joint-audit/training-request.json` |
| `packaging/models/1c94934c6421ec72ed48079cea749668/deployment-contract.json` | 75689 | `fcd3b944a0bd6314daa4f27a050817e3e189e36fc30687cc1623ed7a6700aaef` | `packaging/models/1c94934c6421ec72ed48079cea749668/deployment-contract.json` |
| `packaging/models/1c94934c6421ec72ed48079cea749668/deployment-runtime.json` | 674 | `b9b0385fc48ed013e18b3881877e0a2fd0949b38c76d0399e4b32c6972b67e1b` | `packaging/models/1c94934c6421ec72ed48079cea749668/deployment-runtime.json` |
| `packaging/models/1c94934c6421ec72ed48079cea749668/manifest.json` | 414 | `24428f211159adcf19c9a474487489b1f532e7d7900d7b3549bfefbc927b243a` | `packaging/models/1c94934c6421ec72ed48079cea749668/manifest.json` |
| `packaging/models/1c94934c6421ec72ed48079cea749668/policy.onnx` | 793860 | `1c94934c6421ec72ed48079cea74966868a7a59f7d732e0207d0f7bdaeed3c50` | `archive member above` |
