# Proposed upperbody telemetry/readiness fixture (PR 2)

Runnable React UI preparation, not production telemetry integration. It is not
imported by the application route registry or Config/Demo Mode. No ROS caller,
backend API, publisher, command path or dependency is introduced.

The separate development preview labels every input as synthetic. It covers
missing, reported, stale, disconnected, configuration-mismatch and ownership-
denied examples. Unavailable positions are Unknown, never invented zero.
Controller status, diagnostics and base readiness remain Unknown. Selecting
the physical fixture profile does not connect hardware or approve values.

From web/ with the repository-compatible Node 20 dependencies installed:

```sh
node --test preparation/state-controls.test.cjs
CI=true node node_modules/react-scripts/bin/react-scripts.js test --watchAll=false --runInBand --runTestsByPath src/features/upperbodyPreparation/UpperbodyPreparation.test.jsx
node preparation/build-preview.cjs
node preparation/serve-preview.cjs
```

Open http://127.0.0.1:4186. The loopback host serves only index.html and
bundle.js; it has no proxy or command API. Generated files and browser
JUnit/screenshots live under web/test-results/upperbody-preparation, ignored
by Git. Stop the manual server before the browser command below, which starts
its own server:

```sh
node node_modules/@playwright/test/cli.js test --config preparation/playwright.config.cjs
```

CI runs the state controls, React tests, preview build and browser tests using
existing webpack/Babel/React/Playwright dependencies. Browser checks assert no
ROS caller, external request or websocket is created. CI retains its existing
browser artifact, including the fixture JUnit/screenshots.

## Production integration gates

Owners must supply accepted endpoint names/types, producing nodes, units,
profile/configuration/calibration identity, QoS/durability, acquisition vs
arrival clocks, freshness thresholds, missing/unsupported meanings, controller
ownership and separate base/manipulation readiness. Joint freshness is not
readiness. Reuse #55's per-joint tracker when real bindings are approved.
Every new ROS caller updates #64's exact classification/allowlist tests.

This PR does not provide those contracts, simulation acceptance, controller
health, physical verification or safety evidence. See the owner-input handoff:
https://github.com/openAMRobot/openamrobot-ui/pull/68#issuecomment-7284502979

PR 3 will build on this fixture infrastructure with a local manipulation
state-flow preview. Its production commands remain gated on interfaces #36
integration plus deployed ownership/planning/execution servers.

## Proposed PR 3: local manipulation workflow

This stacked draft extends PR #76 using the same preview commands. Select the
ready fixture, Plan fixture, supply a plan, Preview fixture, supply a preview,
then Execute fixture locally. This only transitions local JavaScript state;
it sends no robot command and previews no real trajectory. Terminal results
are supplied fixtures, not executor evidence. Disconnect/reconnect clears
the operation and never retries it. Missing, stale, mismatched or unowned
inputs block the flow. Gripper, Cartesian and lift execution are unsupported.

Production integration waits for interfaces #36 and agreed deployed servers,
controller ownership, freshness, readiness and gripper contracts. Every future
ROS caller requires endpoint classification, allowlist coverage and tests.
