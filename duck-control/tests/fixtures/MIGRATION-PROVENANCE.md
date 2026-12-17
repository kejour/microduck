# Feetech migration fixture provenance

These local files are test-only fixtures for the first 0.17.8 control-core migration.
They are not selected, installed, or activated by this change. They do not replace any
deployed policy weights. Core migration tests load and checksum ONNX bytes. The later
P1c policy tests explicitly execute the already checked-in `policies/` networks in an
offline process with ONNX Runtime; no motor or robot connection is involved. Training
archives and unrelated release binaries are not included.

Source: the `Microduck-kissqy` repository, immutable commit
`0791fcd44f71c705dc8bb0fbcde405593b52d19b`. Source paths below are relative to
`microduck-hd1910/firmware/`, except paths beginning with `/`, which are repository-relative.
Seven packaging model weights are extracted individually from the runtime archive
at that same commit; each is checked against its original export manifest SHA-256.
All other fixtures are copied byte-for-byte from Git blobs. No missing-asset skip is added.
Local `.gitattributes` files preserve these immutable bytes across checkout platforms.

The Rust modules come from Pollen Robotics' Apache-2.0 firmware workspace and the
fanhao375 (microduck-replica) modifications, whose existing notices are retained.
Models and records have separate rights. In particular, the source's self-trained
models may be subject to personal noncommercial terms, and third-party rights remain
with their owners. This migration makes no broader license grant or commercial-use
claim. `policies/LICENSE`, `packaging/LICENSE`, and the copied original scope, personal
terms, Apache text and third-party attribution index in `migration-licenses/` must be
retained with these fixtures. The source attribution index describes its original
repository; its bundled-location links are not a claim that every component was copied.

Changes from source: only the fixture subset and test-only use are new; fixture bytes
are unchanged. The migration adds modules and trait forwarding, retains upstream
beta-mount and diagnostic behavior, and formats the imported Rust files.

| Destination (workspace relative) | Bytes | SHA-256 | Immutable source |
| --- | ---: | --- | --- |
| `duck-control/tests/fixtures/migration-licenses/Apache-2.0.txt` | 11357 | `c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4` | `/microduck-hd1910/LICENSES/Apache-2.0.txt` |
| `duck-control/tests/fixtures/migration-licenses/Personal-NonCommercial.txt` | 2313 | `5e234ea9a19b2f2c48654f55e3ac7335d7e730647ffd862bab5f7930e0a5b01b` | `/microduck-hd1910/LICENSES/Personal-NonCommercial.txt` |
| `duck-control/tests/fixtures/migration-licenses/THIRD-PARTY.en.md` | 3320 | `45b4c2b038242350fc4d128bc3cd8b346a3c3472e7f55559c6b68f92853df12a` | `/microduck-hd1910/docs/THIRD-PARTY.en.md` |
| `duck-control/tests/fixtures/migration-licenses/THIRD-PARTY.md` | 2979 | `da83308d7a45776a3b523f92f45e5f8ceefc62084fe2d7f9f2bd66c023bc0b4f` | `/microduck-hd1910/docs/THIRD-PARTY.md` |
| `duck-control/tests/fixtures/migration-licenses/source-LICENSE` | 2470 | `03e2f32a34524881e6521983b852f3c6a0e1eea827327f751bcbdc7a9c348498` | `/microduck-hd1910/LICENSE` |
| `packaging/LICENSE` | 11357 | `c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4` | `packaging/LICENSE` |
| `packaging/hd1910-calibration.robot.toml` | 2778 | `b736b91117826ac5eda703179baff2b3bf94bb8405c8d211ea1e24924353d191` | `packaging/hd1910-calibration.robot.toml` |
| `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/deployment-contract.json` | 431817 | `0e645c9298997e2266538bfef68a8fcb3c70d6a4a4a62d64dc5a5c9d52651067` | `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/deployment-contract.json` |
| `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/deployment-execution.json` | 225 | `1e77b8c032cf784a7d3d059d0e8d1a32e71fa49d56e1a399aeac7ebc03e2afc9` | `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/deployment-execution.json` |
| `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/deployment-runtime.json` | 974 | `0a71011ea44943aa51b22efd9cea4da4b23be3533e48a6a94d300b82678b08e2` | `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/deployment-runtime.json` |
| `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/manifest.json` | 5548 | `d61b0ce5745f82fc8553dc6718dfc9b4cd11dc8fc24ad2e40e7323cfb80fe4d5` | `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/manifest.json` |
| `packaging/models/1cbf8730eadd75a5704332c9f3c10f60/policy.onnx` | 795454 | `1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/models/1cbf8730eadd75a5704332c9f3c10f60/policy.onnx` |
| `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/deployment-contract.json` | 425308 | `48ba1c5217705b5af6ef7279e85413346e46de9ab146dc5f8864b95b5514f4ae` | `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/deployment-contract.json` |
| `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/deployment-runtime.json` | 472 | `07580e30eab8e26b0efea5e1266532de843a51165d652d2b098a7efd283d7b02` | `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/deployment-runtime.json` |
| `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/manifest.json` | 4666 | `ba1fbae9b89f19f8c9e8ce2233e75ca5639b6380365ea19aed1160aac76ee3cb` | `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/manifest.json` |
| `packaging/models/67ad09d82f4865d222a7ae06f250cf9f/policy.onnx` | 795427 | `67ad09d82f4865d222a7ae06f250cf9f77f08c27e4f019ee3f7e431a764419fd` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/models/67ad09d82f4865d222a7ae06f250cf9f/policy.onnx` |
| `packaging/models/ee0376c927044cdece056ba1d3e6eac7/deployment-contract.json` | 468205 | `0b3b2183ae873ca0fd289d82fd98f1aec046cd33abf038815eaf1aca14a10005` | `packaging/models/ee0376c927044cdece056ba1d3e6eac7/deployment-contract.json` |
| `packaging/models/ee0376c927044cdece056ba1d3e6eac7/deployment-runtime.json` | 472 | `fbaccdf1bff876c9f29810113f4c911d70f9e4a45c24418529fb52cd901284fa` | `packaging/models/ee0376c927044cdece056ba1d3e6eac7/deployment-runtime.json` |
| `packaging/models/ee0376c927044cdece056ba1d3e6eac7/manifest.json` | 6349 | `b02df1889d690219b900c7a7d41e57ac901c14791f7e27c681fa84eadc17db57` | `packaging/models/ee0376c927044cdece056ba1d3e6eac7/manifest.json` |
| `packaging/models/ee0376c927044cdece056ba1d3e6eac7/policy.onnx` | 795426 | `ee0376c927044cdece056ba1d3e6eac77b3e02ee3f701f1feb437c183ed39a6d` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/models/ee0376c927044cdece056ba1d3e6eac7/policy.onnx` |
| `packaging/roller/crouch/deployment-contract.json` | 479861 | `1b8a22cac01ec433ab0bf79e726d7c7ad78b9106dd087f513b1769bba403956e` | `packaging/roller/crouch/deployment-contract.json` |
| `packaging/roller/crouch/manifest.json` | 6462 | `c43d3c9ad0eed2603064123e40765640894f967614464a02aaa3bbeddf3bae4e` | `packaging/roller/crouch/manifest.json` |
| `packaging/roller/crouch/policy.onnx` | 795485 | `82be20b115d925ab5adfd20c12188364dd841a2c533eba3bfd64fb9212fe4aa4` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/roller/crouch/policy.onnx` |
| `packaging/roller/spin/deployment-contract.json` | 440145 | `d67e72bded6a8e891de1c789ffae08e58a53ceed63bf33fbe91156b9f15b298b` | `packaging/roller/spin/deployment-contract.json` |
| `packaging/roller/spin/manifest.json` | 4841 | `a3339660d84721e98436566bfaf76b019a20da05a14d2ec6a6c096a58ba99002` | `packaging/roller/spin/manifest.json` |
| `packaging/roller/spin/policy.onnx` | 795476 | `621fe9f3ae3463089033c76354f8290e23457898af7e3e78de008af4a7180569` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/roller/spin/policy.onnx` |
| `packaging/roller/standup/deployment-contract.json` | 478642 | `576e89573cb36962f29f9d6fbb4eb46ebc073c14029b0cbec7f97cdc6512d567` | `packaging/roller/standup/deployment-contract.json` |
| `packaging/roller/standup/manifest.json` | 4747 | `53a07090f6bfa9beb376da31fe671988f75001aeaf7450e6de438840295eec6d` | `packaging/roller/standup/manifest.json` |
| `packaging/roller/standup/policy.onnx` | 795427 | `2575b5894bcd8e3fdbe005b1a7b90d9491085726df32000c26cf5b92b7a10ebb` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/roller/standup/policy.onnx` |
| `packaging/roller/swizzle/deployment-contract.json` | 508550 | `a660219b1e665b3407c4520401601b8600e89c7e2a15fbfa11ac4ab28cc6d02b` | `packaging/roller/swizzle/deployment-contract.json` |
| `packaging/roller/swizzle/manifest.json` | 6884 | `931e1cc97624c8ec42bbe4dbf1e58f774a971eb199ec813c34c82d5c642f446a` | `packaging/roller/swizzle/manifest.json` |
| `packaging/roller/swizzle/policy.onnx` | 795459 | `14195135fcaa60cc45c36181d31542e76f07d873261ecae41dca72c0b795fcc8` | `console/updates/Microduck-Robotd-FT6-R17.tar.gz :: Microduck-Robotd-FT6-R17/roller/swizzle/policy.onnx` |
| `policies/LICENSE` | 2664 | `512d652a95c135569376892c64794808a6a052045c2144700d9de27ef8e2b1a0` | `policies/LICENSE` |
| `policies/ground_pick/deployment-contract.json` | 316435 | `2d2e807aadb1f98df7b64e5f3378041db6fd939e5e286a9958f1b1540ab21fee` | `policies/ground_pick/deployment-contract.json` |
| `policies/ground_pick/deployment-runtime.json` | 472 | `17d8dac2df102ea80b9ce8513ab45a10e60d16d913cbdaca330d4a01e329e907` | `policies/ground_pick/deployment-runtime.json` |
| `policies/ground_pick/manifest.json` | 5556 | `12d6870830a48bdc00f9c1dd961e09263919c535cb2604d31659e080ff497b83` | `policies/ground_pick/manifest.json` |
| `policies/ground_pick/policy.onnx` | 795476 | `b14e3a8b56ddbb8d2d831e727774a168c8f5b00194e3e431ae7593a840498c69` | `policies/ground_pick/policy.onnx` |
| `policies/roulade/deployment-contract.json` | 278563 | `2e40493605eac00978db51bcc0e127d6681fb78b170694f979c703bcd8dff330` | `policies/roulade/deployment-contract.json` |
| `policies/roulade/deployment-runtime.json` | 472 | `5be6255feba32d60fcffaa98b5333d244c738d25320b5761304b9448a9444a73` | `policies/roulade/deployment-runtime.json` |
| `policies/roulade/manifest.json` | 3879 | `f097326d4331fdd298e2d4ad4e7ade8aec8d8148195b0db2e0b30b968dce15b5` | `policies/roulade/manifest.json` |
| `policies/roulade/policy.onnx` | 795451 | `59e15d7b04d0c40e9b11b8a70bdecae6da87a5e096efc204fb58eea304fcbbac` | `policies/roulade/policy.onnx` |
| `policies/sitstand/deployment-contract.json` | 75689 | `fcd3b944a0bd6314daa4f27a050817e3e189e36fc30687cc1623ed7a6700aaef` | `policies/sitstand/deployment-contract.json` |
| `policies/stand/deployment-contract.json` | 352952 | `5db434f4255858b88f26312e0286ed8801df94fda735e13f9f290eecbd2d17a1` | `policies/stand/deployment-contract.json` |
| `policies/stand/deployment-runtime.json` | 1029 | `ffc1c8b29fe916131c26cb2959d9067bce59729b3c49f54bd559c6c465370134` | `policies/stand/deployment-runtime.json` |
| `policies/stand/manifest.json` | 5470 | `b34e9c57743571e91680ade1d646149ad8a831ebb19116d41a18a36e4312f2d7` | `policies/stand/manifest.json` |
| `policies/stand/policy.onnx` | 795462 | `a481d9f211f31d9476ab1a319fe362a21ef0879d9fa59442a122845af598268c` | `policies/stand/policy.onnx` |
| `policies/walk/deployment-contract.json` | 431990 | `8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e` | `policies/walk/deployment-contract.json` |
| `policies/walk/deployment-execution.json` | 225 | `1e77b8c032cf784a7d3d059d0e8d1a32e71fa49d56e1a399aeac7ebc03e2afc9` | `policies/walk/deployment-execution.json` |
| `policies/walk/deployment-runtime.json` | 974 | `0a71011ea44943aa51b22efd9cea4da4b23be3533e48a6a94d300b82678b08e2` | `policies/walk/deployment-runtime.json` |
| `policies/walk/manifest.json` | 5548 | `d61b0ce5745f82fc8553dc6718dfc9b4cd11dc8fc24ad2e40e7323cfb80fe4d5` | `policies/walk/manifest.json` |
| `policies/walk/policy.onnx` | 795454 | `1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f` | `policies/walk/policy.onnx` |
| `test-data/bno08x-fusion-replay/fall-realign.csv` | 82146 | `f2951ea3fa01fef029aee23250fc5151f8138bfd4c73b8eb47f27888b40e78aa` | `test-data/bno08x-fusion-replay/fall-realign.csv` |
| `test-data/bno08x-fusion-replay/fall-walk.csv` | 95281 | `c99d18bd0c0aa66467f55204103e57d2297124080958da4d20eca62987fdd0fc` | `test-data/bno08x-fusion-replay/fall-walk.csv` |
| `test-data/bno08x-fusion-replay/home-still.csv` | 38631 | `5ad1bc61f18d29f7fc3a4af5e0bd3e9d9b4f6b1cb2e53603432c6fc3cb0b7c88` | `test-data/bno08x-fusion-replay/home-still.csv` |
| `test-data/bno08x-fusion-replay/walk-glitch.csv` | 91184 | `3cd1ce7dcb060bc3292f4a4bde6c4a60debbf0b67364e57a0369cf53b939e1e6` | `test-data/bno08x-fusion-replay/walk-glitch.csv` |
| `test-data/ground-pick-legacy/deployment-contract.json` | 83437 | `10c50749b3f5520ea8564b8cbced0ada7050919aee37eb0dff8055b1c9d8f4c4` | `test-data/ground-pick-legacy/deployment-contract.json` |
| `test-data/ground-pick-legacy/deployment-runtime.json` | 472 | `46a2ac34a78f2f4d79d55b0befd3f3d70f7dcc3034075fc58b5aebde1cc154cc` | `test-data/ground-pick-legacy/deployment-runtime.json` |
| `test-data/ground-pick-legacy/manifest.json` | 1870 | `a9a5cb024b6616958bf4fefeff88f4b785ceb468cbbc0ff757f85527861fa773` | `test-data/ground-pick-legacy/manifest.json` |
| `test-data/ground-pick-legacy/policy.onnx` | 793831 | `2b69fa681ed06f7ded9e2a2d12ba5c6776ec87308ac4a299e4b8196199c17f24` | `test-data/ground-pick-legacy/policy.onnx` |
| `test-data/roulade-legacy/deployment-contract.json` | 83228 | `ed711ad5a9d13f02d88901c0e238b56766d75a6b986ca022ca7006bbc7bed527` | `test-data/roulade-legacy/deployment-contract.json` |
| `test-data/roulade-legacy/deployment-runtime.json` | 472 | `a97e034fce4425d28a7e064ac8bebb4d81182dfa95bb82945ccdacf371a0eff9` | `test-data/roulade-legacy/deployment-runtime.json` |
| `test-data/roulade-legacy/manifest.json` | 1778 | `e769abfd3681d002f96f6964bb64507d5f246e5056de63992f149787bcbefbb8` | `test-data/roulade-legacy/manifest.json` |
| `test-data/roulade-legacy/policy.onnx` | 793837 | `8fdaf12c7478a8314a63647a466bfa34ba1f15a7d9a5cb3b6ffa242719666168` | `test-data/roulade-legacy/policy.onnx` |
| `test-data/walk-teacher14000/deployment-contract.json` | 322953 | `1eebaab9d9c23f22f74e67b7225364fe71267328359449d29b72ac965108a3a7` | `test-data/walk-teacher14000/deployment-contract.json` |
| `test-data/walk-teacher14000/deployment-runtime.json` | 975 | `7ba358aee0c47745cd8934eb70e59044de0ffc29278de9b225f7b7605faa0531` | `test-data/walk-teacher14000/deployment-runtime.json` |
| `test-data/walk-teacher14000/manifest.json` | 5528 | `ec0202b79847a6eadf44d59b5a3d0aaecf0ca1828bcfef6250dabdf31978dc0c` | `test-data/walk-teacher14000/manifest.json` |
| `test-data/walk-teacher14000/policy.onnx` | 794532 | `9e3ff8bde021be28a728c02dbd8e7aaf9b447dd75545dacaa72ccec8e9ec7e6c` | `test-data/walk-teacher14000/policy.onnx` |

## P1c offline numerical regression tests

`robotd/src/migration_joint_uniform_tests.rs` and
`robotd/src/migration_unfiltered_skill_tests.rs` are adapted from the respective
`robotd/src/joint_uniform_tests.rs` and `robotd/src/unfiltered_skill_tests.rs` at the
same immutable source commit above. Their original SHA-256 hashes are
`4477064451536bf84be3061300a6230f8fc1288c55f04b6d1b36635631161910` and
`3e3e2392aac7d997bdad24dd191841b12c326dd6e5fee18d424725a80dee761d`.
The source workspace license and third-party notices are preserved in
`migration-licenses/`. Adaptations make the runtime requirement explicit and build
skill inputs locally instead of requiring source deployment configuration. The tests
use existing checked-in weights and sidecars; P1c adds no policy weights or selected
runtime configuration. Contract corruption and nondefault Home/scale cases modify
only temporary test copies. No process-wide deployment globals are installed.
