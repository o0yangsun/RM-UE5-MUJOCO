# Asset provenance and licensing

The MIT license applies to the project's original simulation, bridge, launcher and verification code. Unreal Engine remains subject to Epic Games' own license.

The project maintainer has authorized redistribution of the supplied battlefield and robot models in this repository. Original ownership and any upstream license restrictions remain applicable. This permission does not imply that third-party models are relicensed under MIT.

| Assets | Provenance |
| --- | --- |
| `arena/`, UE Arena and field components | RoboMaster 2027 field drawings, [official release](https://bbs.robomaster.com/article/1970956?source=1), and the source conversion identified in [arena/provenance.json](../arena/provenance.json). The official article records CC BY-NC-SA 4.0; respect applicable model and drawing license conditions. |
| `assets/arm_v8/`, UE Robot assets | Engineering robot V27 CAD model supplied and authorized for publication by the project maintainer. |
| `assets/hall/`, UE Hall | [Community Sports Hall and Changing Rooms](https://3dassets.dev/packs/community-sports-hall-and-changing-rooms), CC0 1.0. |

Generated field mesh `field25.bin` is reconstructed from the included arena mesh source with `tools/bake_field.py`. UE binaries, shader caches, runtime logs, device calibration, and historical test artifacts are excluded.

RoboMaster names and marks identify the real competition and model context. The simulation is an independent training project.
