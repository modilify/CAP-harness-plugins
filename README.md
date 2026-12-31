# CAP Harness plugins

[CAP Harness](https://capharness.modilify.tech/en/) is a Code as Policy workspace. Write a task in Python, choose which methods it can call and review each run. The plugins in this repository add optional capabilities to that workspace.

## Choose a plugin

| Plugin | Capabilities | Device access |
| --- | --- | --- |
| [reBot B601-DM](b601_dm/README.md) | Kinematics, trajectory planning, gripper simulation and observation replay | Optional read-only telemetry from a local service |
| [Unitree R1-7A](r1_7a/README.md) | Left and right arm models with a seven-axis Python driver | Mock by default, with optional serial control |

## Install

Use the `cap` CLI from CAP Harness 0.1.7. For the [npm distribution](https://www.npmjs.com/package/@modilify/cap-harness), install Node.js 24 or later, Pixi and pnpm. You can replace `cap` with `npx @modilify/cap-harness@0.1.7`. For assembly and simulation, set `CAP_ENVIRONMENT=default` before starting the web workspace.

```sh
git clone https://github.com/modilify/CAP-harness-plugins.git
cd CAP-harness-plugins
```

Preview the plugin you want and review its source before installing. Plugins can run Python and native code with your local permissions. Installation applies to every project in the same `CAP_HOME`.

### B601-DM

```sh
cap plugin preview ./b601_dm
cap plugin add ./b601_dm
cap plugin run @cap-harness/b601-dm check
```

[Plan a trajectory and run it in simulation](b601_dm/README.md#try-a-python-task)

### R1-7A

```sh
cap plugin preview ./r1_7a
cap plugin add ./r1_7a
cap plugin run @cap-harness/r1-7a check
```

[Run a Python task with the mock driver](r1_7a/README.md#try-a-python-task)

Both checks read local files without connecting to a device. Learn more in the [CAP Harness user guide](https://capharness.modilify.tech/en/guide/) or [discover other plugins](https://github.com/topics/cap-harness-plugin).

## Integration tests

Each plugin guide describes its standalone tests. To check the plugins against the published application, run the following from this repository's root. Pixi uses the package's locked `default` environment. The tests exercise method access, cancellation, localized errors, transforms and scene export without a device or an AI account.

```sh
npm install --prefix .cap --ignore-scripts --no-save @modilify/cap-harness@0.1.7
node tests/integration.mjs .cap/node_modules/@modilify/cap-harness
```

## License

Copyright © 2026 Modilify. The plugin software is licensed under the [GNU Affero General Public License, version 3 only](LICENSE) (`AGPL-3.0-only`). The [B601-DM hardware design](b601_dm/README.md#source-and-license) retains CERN-OHL-W-2.0. The [Unitree SDK components](r1_7a/README.md#source-and-license) retain BSD-3-Clause. CAP Harness is distributed separately.
