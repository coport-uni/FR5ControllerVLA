# FR5ControllerVLA

Teach a Fairino **FR5** arm laboratory manipulation by demonstration and
run the trained policies on the real robot. This repository is a fork of
[LeRobot 0.5.1](https://github.com/huggingface/lerobot) with an FR5
follower, an FR5 leader for teleoperation, and the scripts, scores and
recordings behind a factorial comparison of **ACT**, **π0** and **π0.5**
on three bench tasks at 50, 100 and 200 demonstrations.

![ACT trained on 200 demonstrations turns the air valve through 90 degrees](media/readme/fr5_valve_act_200.gif)

*ACT trained from scratch on 200 demonstrations turns the air valve
through 90 degrees (ceiling camera, 4x speed). The clip is trial 1,
attempt 1 of `outputs/evaluation/task3_act_200.webm`. This condition
scored 10 of 10 in all five trials
([results](#results)).*

---

## Quick start

Run these from the repository root with the `lerobot` environment active
(first-time setup is [below](#setup)). Running a policy needs two
machines: a GPU machine that serves the policy and the robot PC that
drives the FR5.

### 1. Start the policy server (GPU machine)

```bash
python3 -m lerobot.async_inference.policy_server \
  --host=0.0.0.0 --port=17044 --fps=20 --inference_latency=0.01
```

The server starts empty. The client sends the checkpoint name during the
handshake, and the server downloads it from the Hugging Face Hub.
`8__run_server.sh` runs this command.

### 2. Run a trained policy on the FR5 (robot PC)

> [!WARNING]
> This command moves the robot. Clear the workspace and keep the
> emergency stop within reach.

```bash
python3 -m lerobot.async_inference.robot_client \
  --server_address=<gpu-machine>:17044 \
  --robot.type=fairino_follower --robot.ip_address=192.168.58.2 \
  --robot.gripper_enabled=true --robot.id=fr5_follower \
  --robot.cameras="{ \
      top_left:  {type: opencv, index_or_path: '/dev/video18', width: 640, height: 480, fps: 20}, \
      top_right: {type: opencv, index_or_path: '/dev/video19', width: 640, height: 480, fps: 20}, \
      hand: {type: intelrealsense, serial_number_or_name: '<serial>', width: 640, height: 480, fps: 30}}" \
  --pretrained_name_or_path=coport-uni/FR5_task3_turn_the_sliver_air_valve_90_degress_counterclockwise_200_act_h200_model \
  --policy_type=act --policy_device=cuda \
  --actions_per_chunk=40 --chunk_size_threshold=0.6 \
  --aggregate_fn_name=weighted_average \
  --task="turn the sliver air valve 90 degress counterclockwise" \
  --fps=20
```

The task string is the instruction stored in the dataset, spelling
included, because it is the string the language-conditioned policies
were trained on. ACT ignores it.

`9__run_client_act.sh`, `9__run_client_pi0.sh` and `9__run_client_pi05.sh`
wrap this command for our setup. They also restart the server over SSH
and open the tunnel, so the host names and paths inside them are
specific to our machines.

### 3. Switch policy or task

| Policy | `--policy_type` | `--actions_per_chunk` | `--chunk_size_threshold` | Server `--inference_latency` |
|---|---|---|---|---|
| ACT | `act` | 40 | 0.6 | 0.01 |
| π0 | `pi0` | 50 | 0.7 | 1 |
| π0.5 | `pi05` | 50 | 0.7 | see `8__run_server.sh` |

All 27 checkpoints are public under
[huggingface.co/coport-uni](https://huggingface.co/coport-uni). The full
list of names is in the three client scripts. The pattern is
`FR5_task<N>_<instruction>_<50|100|200>_<act_h200|pi0_b200|pi05_b200>`,
with a `_model` suffix on most names.

### 4. Recompute the scores and figures

No robot or GPU is needed.

```bash
python claude_test/eval_score_analysis.py
```

This reads the score workbook `outputs/evaluation/data.xlsx` and writes
`trials.csv` (135 rows), `conditions.csv` (27 rows), `tables.md` and the
figures to `outputs/evaluation/analysis/scores/`.

### 5. Watch or re-analyse an evaluation recording

The recordings are stored with Git LFS. Fetch one, then segment it into
attempts:

```bash
git lfs pull --include="outputs/evaluation/task3_act_200.webm"
./10__analyze_evaluation.sh outputs/evaluation/task3_act_200.webm
```

### 6. Collect your own demonstrations

```bash
bash 4__fr5_leader_follower.sh   # leader in drag-teach mode, follower mirrors it
bash 5__fr5_record_task3.sh      # record a dataset
bash 7__train_act_task3_h200.sh  # train ACT on it
```

---

## Results

Five trials per condition, two consecutive attempts per trial. A trial
scores 2 points for finishing within the time limit, 4 for at least one
success and 4 for two successes, for a maximum of 10. The table gives
the mean score.

| Task | Policy | 50 | 100 | 200 |
|---|---|---|---|---|
| Bottle transfer | ACT | 7.2 | 6.8 | 8.4 |
| | π0 | 9.2 | 7.6 | 3.6 |
| | π0.5 | 0.0 | 0.0 | 0.0 |
| Tablet pouring | ACT | 1.6 | 0.8 | 6.4 |
| | π0 | 0.0 | 1.6 | 5.2 |
| | π0.5 | 0.0 | 0.0 | 1.6 |
| Valve rotation | ACT | 9.2 | 9.2 | 10.0 |
| | π0 | 7.2 | 6.4 | 10.0 |
| | π0.5 | 0.0 | 3.2 | 10.0 |

Pooled over tasks and budgets, ACT succeeded in 36 of 45 trials, π0 in
32 of 45 and π0.5 in 9 of 45. With five trials per condition the Wilson
95 % interval on 5/5 is 57 to 100 %, so differences between single
conditions are not significance claims.

![Mean score and successful trials for every condition](outputs/evaluation/analysis/scores/fig1_heatmap.png)

The full analysis, including component rates and the operator's failure
notes, is in
[outputs/evaluation/analysis/scores/README.md](outputs/evaluation/analysis/scores/README.md).

## Data and checkpoints

| Item | Where | Count |
|---|---|---|
| Demonstration datasets | [huggingface.co/coport-uni](https://huggingface.co/coport-uni), datasets `FR5_task<N>_..._<50\|100\|200>` | 9 |
| Trained checkpoints | [huggingface.co/coport-uni](https://huggingface.co/coport-uni), models | 27 |
| Per-trial scores | `outputs/evaluation/analysis/scores/trials.csv` | 135 trials |
| Score workbook | `outputs/evaluation/data.xlsx` | 1 |
| Evaluation recordings | `outputs/evaluation/*.webm` (Git LFS) | 29 files |

The datasets are nested: the 50 demonstrations of a task are contained
in its set of 100, and those in its set of 200.

## Hardware

| Part | Model |
|---|---|
| Follower and leader arm | Fairino FR5, six axes |
| Gripper | DH-Robotics PGI-140 |
| Ceiling cameras | 2 x Hikvision DS-2DE2C400MWG-E, streamed at 640 x 480 |
| Wrist camera | Intel RealSense D455 |
| Follower address | 192.168.58.2 |
| Leader address | 192.168.59.2 |

## Setup

Python 3.12 or newer.

```bash
git clone https://github.com/coport-uni/FR5ControllerVLA
cd FR5ControllerVLA
conda create -n lerobot python=3.12 -y && conda activate lerobot
pip install -e ".[async,pi,intelrealsense]" openpyxl
```

`async` adds the policy server and client, `pi` adds what π0 and π0.5
need, and `intelrealsense` adds the driver for the wrist camera.
`openpyxl` is needed only by the score analysis in Quick start 4. This
command was checked in a fresh Python 3.12 environment on Linux on
2026-12-23: it installs 128 packages, including torch 2.10.0, and the
server, client, FR5 and policy modules import. The Fairino SDK is vendored under
`src/lerobot/robots/fairino_follower/fairino`.

Camera setup is in `1__setup_camera.sh` and `2__find_camera.sh`.

## Repository map

| Path | Content |
|---|---|
| `1__` to `3__` scripts | Camera setup and keyboard jogging |
| `4__fr5_leader_follower.sh` | Leader and follower teleoperation |
| `5__fr5_record_task*.sh` | Dataset recording for the three tasks |
| `6__replay.sh` | Replay a recorded episode |
| `7__train_*.sh` | Training for ACT, π0 and π0.5 |
| `8__run_server.sh`, `9__run_client_*.sh` | Policy server and robot client |
| `10__analyze_evaluation.sh` | Segment a recording into attempts |
| `src/lerobot/robots/fairino_follower` | FR5 follower |
| `src/lerobot/teleoperators/fairino_leader` | FR5 leader |
| `outputs/evaluation` | Scores, recordings and analysis |

## Citation

The paper that reports these experiments is in preparation. A citation
entry and an archived release with a DOI will be added here.

## Licence

Apache 2.0, inherited from LeRobot. See [LICENSE](LICENSE).
