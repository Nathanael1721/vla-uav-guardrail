"""
Foreign drone VLAs behind VLA server protocol v2: DroneCATS and RaceVLA, flown
on our red-car follow through the same clients, scenario, scoring and Shield as
our fine-tuned AeroVLA (demo/vla_server_v2.py).

    # DroneCATS-Cosmos3-Edge-2B (NAVER). Needs transformers>=5.18: the dronecats env
    C:/Users/natha/.conda/envs/dronecats/python.exe demo/vla_server_foreign.py serve \\
        --model dronecats --weights D:/models/dronecats/DroneCATS-Cosmos3-Edge-2B \\
        --port 8791 --log demo/out/vla_server_foreign/dronecats.jsonl
    #   ... the detector's 768x432 frames instead (vla_fly --vla-front-source detector)
    #   ... --front-source detector
    # RaceVLA drone6_all (Skoltech; a full OpenVLA-7B fine-tune): the vla-real env
    C:/Users/natha/.conda/envs/vla-real/python.exe demo/vla_server_foreign.py serve \\
        --model racevla --weights "D:/models/racevla/RaceVLA_models/drone6_all/<run>" \\
        --port 8792 --log demo/out/vla_server_foreign/racevla.jsonl
    # a scripted stand-in: native outputs given, no model, no GPU (identity fake:...)
    python demo/vla_server_foreign.py serve --model dronecats --port 8793 \\
        --weights D:/models/dronecats/DroneCATS-Cosmos3-Edge-2B \\
        --fake-native '{"action":"go","point":[500,500],"depth_m":20}'

A DROP-IN FOR THE AEROVLA SERVER
--------------------------------
Same transport, ops and validation as demo/vla_server_v2.py, whose protocol
core this subclasses (V2Server): hello / infer / shutdown, every request
checked by guardrail/aerialvla_codec.validate_request, every ok=false answer
with every key, the JSONL log, the health block, one model lock. An infer
answer has protocol v2's keys plus three:
  native   the model's OWN output (its text, or its seven action tokens),
           what it was read as, the command and history it was asked with,
           the camera_aux and the image size it saw, what of the request it
           ignored;
  mapping  how that became the step: the rule, the requested continuous
           step, which axes were clipped, the bins, the step flown, every
           intermediate (bearing, elevation, velocities, the dropped lateral);
  timing   the model's own phases and the whole server time.
`raw_text` is the step TEXT the mapping produced ("59 49 70</s>", "00 49 49
LAND</s>"), read back through the codec's strict reader (parse_action) so
bins, step and land are exactly what the AeroVLA server would answer for that
text, and every client parses it unchanged. A native output the reader of
its family refuses is parse_ok false, step null, raw_text "": the client
holds zero, as for a malformed AeroVLA answer. All three blocks are in the
JSONL log, and guardrail/vla_link keeps native and mapping in the client's
own vla_steps.jsonl record: no silent conversion.

What the request's other fields mean here: the phrase and hint_source are
validated and ignored (neither model takes a compass hint; recorded under
native.ignored), the down frame is ignored (bottom_tile "none"), a CSP arm
is refused (neither prompt has the slot: an A/B that changes nothing would
report "no effect") - except by AIoT-VLA since 2026-11-18, whose object words
the CSP text is put in front of, inside its backbone's text window
(AIOTVLAFamily, THE CSP SLOT) - and the object words become the model's
command.

DRONECATS (naver-ai/DroneCATS-Cosmos3-Edge-2B, read at HF revision e9004010,
2026-10-27: README model card, prompts/*.txt, chat_template.jinja; the
paper, arXiv 2609.01404 v2, Sec. 2 and Appendix A.2 / C)
-----------------------------------------------------------------------
INPUT. One frame, at most 640 px wide (the card: "if image.width > 640:
resize to (640, int(h*640/w)), Image.BOX"; the paper's simulator renders
1280x720 and gives the model 640x360 at 90 deg - our FrontCamera's 768x432
at 90 deg becomes exactly that, VLAFront stays 256x256). The prompt files
verbatim: system_prompt.txt .format(frame_w, frame_h, quarter_x=w//4,
quarter_y=h//4), user_prompt.txt .format(instruction, history), and the
image with `camera_aux` = json.dumps({"width", "height", "fx", "fy"}),
fx = fy = round(k * w, 2), k = 1 / (2 tan(hfov/2)) - on EVERY request (the
card: without it the template leaves its <|camera_aux|> placeholder in the
prompt and the model gets an input it was never trained on; the real
backend refuses to run such a prompt). apply_chat_template(add_generation_
prompt=True, enable_thinking=False, skip_reasoning=True), greedy, 128 new
tokens (1024 right after a THINK, when the reply carries the planning
fields of plan_response_schema.json).
  The command: "go to <the object>" ("a red car" -> "go to the red car"):
the paper's tracking episodes use the same "go to" referring expression
as approach (Sec. 2.2; "the target moves along a one-way route").
  The history: the last <= 5 actions, oldest first, in the card's lines
      "  step 1 of 2: ROTATE angle=-90deg  [done, 1.5s]"
      "  step 2 of 2: GO x=402 y=656 depth=3.2m  [in progress]  <- latest"
(done = the time to the next request's capture), "(none yet - this is the
first step)" before the first (with the card's em dash). The card shows two
lines; numbering within the window of five is this server's reading. Kept
per connection (one thread per connection), reset on hello (every
RemoteVLA connection starts with one) and on a gap of more than
--history-gap-s between captures, or a capture time that runs backwards.
A malformed answer is not an action and is not added.

OUTPUT -> STEP (rule dronecats_go_rotate/1; the paper's A.2 executor):
  go {point [x, y] on 0..1000, depth_m d}: d is CANONICAL depth along the
    optical axis (a reference camera with fx/W = 1, 53 deg; Appendix C:
    D = d * fx/W), so D = d * k metres. The pixel px = x*W/1000, py =
    y*H/1000 back-projects (A.2: square pixels, principal point at the
    centre) to right X = (px - W/2)/fx * D, down Y = (py - H/2)/fy * D,
    forward Z = D, rotated from the camera's pitch p (+ up; FrontCamera's
    -20 deg) to the level frame: F = Z cos p + Y sin p, D_n = -Z sin p +
    Y cos p, R = X. Then bearing = atan2(R, F) (+ right = clockwise, as
    AeroVLA's dpsi), horizontal h = hypot(F, R), down v = D_n, and the
    paper's executor: altitude held (v = 0) while |v| < 0.15 h; one step at
    most 3 m (1.2 m/s held at most 2.5 s): the (h, v) vector scaled to 3 m;
    then x0.6 while D < 5 m, x0 while D < 2 m (the paper does not say
    whether the 0.6 applies before or after the cap: after, the cautious
    reading). fwd_m = h * scale, down_m = v * scale, dpsi_rad = bearing.
    --go-executor direct keeps the whole ray (fwd = h, down = v, no hold,
    cap or bands; the codec's 5 m clips it). Differences from the paper's
    executor, kept as they are: it yaws in place first beyond an 8 deg
    bearing, AeroVLA's step turns first and rotates only from 14.3 deg
    (0.25 rad, the client's StepTracker); it flies a body-frame velocity,
    the step flies along the new heading.
  rotate {angle_deg}: clamped to +-90 (the paper's parser), dpsi = angle
    (+ right), no translation; the codec's yaw range then clips +-63 deg
    (1.1 rad), recorded.
  think: the zero step "00 49 49" (hold one step; the next prompt carries
    THINK in its history, the model plans).
  finished: "00 49 49 LAND" (arrived; the follow client holds it as
    arrival, never a landing).

RACEVLA (SerValera/RaceVLA_models drone6_all, HF revision d14f98f9; code
github.com/SerValera/RaceVLA at 46f7e27, read 2026-10-27: server/server.py,
drone/vla_ws/src/vlm_drone/scripts/drone.py; the paper, arXiv 2503.02572)
--------------------------------------------------------------------------
INPUT. OpenVLA's prompt, server.py:32:
    "In: What action should the robot take to {instruction}?\\nOut:"
with the instruction "fly to <the object>" by default (drone.py:30 flies
"Fly through the gates and avoid obstacles"; the paper's are "Fly through
the arch gate", ...: --command takes a fixed instruction too). One frame,
the processor's own 224x224 resize; converted to grey (replicated to RGB)
by default, because drone.py:28 reads /t265/fisheye1/image_raw, the T265's
monochrome fisheye, through cv_bridge as bgr8 (drone.py:215) - our pinhole
colour camera cannot be made fisheye, only grey (--keep-color: as sent).
  Inference is predict_action's own arithmetic, done here so the tokens
are on record: the empty token 29871 appended after "Out:", greedy
generate of 7 tokens with input_ids and pixel_values only (an attention
mask passed with it is not extended for the appended token:
memory/real-vla-integration), then modeling_prismatic.py's predict_action:
bin = vocab_size - token - 1 (vocab 32064 - 64 padding = 32000), clipped
to 0..254, normalized = bin_centers[bin] of linspace(-1, 1, 256), and
un-normalised with dataset_statistics.json under the unnorm key (the
file's only one, "drone_set6_all" for drone6_all; server.py:35 names
"drone_set3" for its older drone3 model): a = 0.5 (n + 1)(q99 - q01) + q01
where mask is true, n where it is false (the gripper slot).

OUTPUT -> STEP (rule racevla_velocity/1). server.py:43-50: vx = a[0], vy =
a[1], vz = a[2], delta_yaw = a[5] (a[3], a[4], a[6] unused; recorded).
drone.py:37-39 and 66-71: the flown velocity is vel_l_xy 1.875 * (vx, vy),
rotated by the drone's ENU yaw into the map frame - the standard rotation
of a body vector, so x is forward and y is LEFT (ROS FLU) - climb vel_k_z
0.5 * vz (MAVROS setpoint_velocity/cmd_vel, ENU: + up), yaw rate yaw_k
1.5 * delta_yaw as twist.angular.z (drone.py:242: rad/s, ENU + =
counter-clockwise). Held until the next prediction: drone.py:208 predicts
on every 20th image of the 30 Hz T265 stream (0.67 s); the paper reports
4 Hz. Over the horizon T (--horizon-s, 1.0 s by default):
    fwd_m = 1.875 vx T     down_m = -0.5 vz T     dpsi_rad = -1.5 delta_yaw T
(dpsi + = clockwise, hence the sign). The lateral 1.875 vy T has no slot in
AeroVLA's step: dropped, recorded as lateral_left_m_dropped. A negative fwd
(backwards) clips to 0, recorded. Fly it with vla_fly --step-as-rate T
(the step flown as a velocity over T, i.e. RaceVLA's own velocity).

THE STEP TEXT (both). The continuous step is clipped to the codec's ranges
(fwd 0..5 m, down -5..5 m, dpsi -1.1..1.1 rad; clipped axes recorded) and
written as the NEAREST bin, round((v - lo) / (hi - lo) * 98): the client
decodes a bin at its cell's lower edge (aerialvla_codec.dequantize), so the
nearest edge is the closest step it can fly, within half a bin. (The
training labels use truncation, quantize: right for labels a model learns,
a full bin of bias for a value that is flown.)

IDENTITY. hello names the model itself, "<family>/<name>@<first 8 hex of
weights_sha256>" with `variant` "foreign" and the `foreign` block
aerialvla_codec.foreign_block validates (bottom_tile "none", speed_words
null, the front_source and its camera; the upstream sources, the mapping
rule and this server's configuration), so a flight records it under its
own name (vla_mission.model_id_for -> "<family>:<name>"), tools/todo.py
counts it as a VLA of that family, and a client refuses it when its
lower tile, speed words or front camera differ (vla_mission.
bottom_tile_check, speed_words_check, front_source_check). weights_sha256
is guardrail.manifest.weights_digest over the shards
model.safetensors.index.json names, plus RaceVLA's dataset_statistics.json
(it changes every action), cached in vla_server_v2's sidecar; hello's
`weight_files` lists them, so a flight on this host compares the digests.
precision bf16, nf4 (bitsandbytes 4-bit) or int4 (torchao int4 weight-only,
DroneCATS only: the Orin's choice, as the PyPI bitsandbytes wheel has no
sm_87 kernels); quantised DroneCATS keeps its vision encoder, projector and
lm_head in bf16. attn sdpa or eager (RaceVLA's server.py:19 uses
flash_attention_2, not installed here). The scripted stand-in is
"fake:<family>-scripted" with no digest: never a VLA.

COGNITIVEDRONE AND BITVLA (2026-11-17, ARCH-06; written before any weights)
--------------------------------------------------------------------------
The grant's switchable backends (architecture-constraints.md: "CognitiveDrone,
OpenVLA generic, BitVLA, in-house stubs"). Both adapters are tested on
scripted native outputs only; neither model had run when they were written
(BitVLA's first load: below) and neither has flown. Without the download, serve refuses before anything loads, naming
the files that are missing (REQUIRED_FILES).
  CognitiveDrone (Skoltech, arXiv 2503.01378): an OpenVLA-7B fine-tune that
answers "a four-component control signal (Vx, Vy, Vz, omega)" at 10 Hz.
Checked on 2026-11-17: Hugging Face has no model repository for it (no
model under ArtemLykov or SerValera other than RaceVLA_models), and
cognitivedrone.github.io links the dataset (ArtemLykov/cognitiveDrone_dataset)
and a data collector only. The paper gives no prompt, units, frame or bin
count; the adapter uses the same OpenVLA token reader and body-FLU reading
as its sibling RaceVLA (same lab, same OpenVLA code): OpenVLA's prompt, the
action tokens un-normalised with its dataset_statistics.json, the
velocities body FLU (x forward, y LEFT, z up, omega + counter-clockwise).
Unit gains and colour frames are ASSUMPTIONS, not RaceVLA's values (RaceVLA
uses RACEVLA_GAINS and grey frames); so are the frame, the units and the
sign of omega, since CognitiveDrone publishes no code. A 4-D statistics file is read
(vx, vy, vz, omega) = a[0..3]; a 7-D one RaceVLA's way, a[0, 1, 2, 5].
Rule cognitivedrone_velocity4/1: over the horizon T, fwd = vx T, right =
-vy T (the lateral step, kept: the 4-D contract has vy), down = -vz T,
dpsi = -omega T. To re-check against its code once released.
  THE SLOT IS LOSSY (both families): the step goes through AerialVLA's step
codec (RANGES), which cannot carry a backward step - fwd_m is 0..5 m, so
vx < 0 is flown as vx = 0 - and caps a heading change at 1.1 rad per
horizon (|omega T| > 1.1 rad is clipped); right_m is +-2.5 m and down_m
+-5 m. encode_step records each clip ("clipped", per axis); the shape
conforms, the backward half of vx does not reach the Shield.
  BitVLA (ICT-CAS, arXiv 2506.07530; github.com/ustcwhy/BitVLA, MIT): a
ternary (1.58-bit) 3 B VLA on the OpenVLA-OFT recipe: parallel decoding of
an action CHUNK (NUM_ACTIONS_CHUNK x ACTION_DIM, un-normalised by the
model's own predict_action with its dataset_statistics.json and an L1
regression action head). Its published checkpoints are LIBERO manipulation
fine-tunes (7-D end-effector deltas + gripper): no drone checkpoint exists.
Rule bitvla_chunk_velocity4/1: the chunk's first row a, read as body FLU
(a[0], a[1], a[2]) and a yaw rate a[5], through the same velocity-4 mapping;
a[3], a[4], a[6] and the other rows are recorded, not flown. With a LIBERO
checkpoint that is a conformance shell (an arm's delta flown as a velocity),
not a drone pilot: a drone fine-tune of BitVLA (its released fine-tuning
code) is what would make it one.
  First real load, 2026-11-22, on the AGX Orin (docs/data/
bitvla_loader_20261122): the LIBERO-Spatial checkpoint through BitVLAModel
in its own environment (its transformers fork), the protocol core and the
CLI server on loopback; the 2026-11-17 loader could not have run and was
rewritten to its evaluator's (BitVLAModel). Not flown.

IMPORTS. No torch, transformers or Pillow at module level. The dronecats
env has no pydantic or shapely, which guardrail/__init__ (the Shield)
needs: the codec and guardrail.manifest are stdlib-only, so when the
package cannot be imported it is registered by its path alone
(_import_codec) and the server imports the codec without it.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import re
import string
import sys
import threading
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "demo"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def _import_codec():
    """guardrail.aerialvla_codec, with or without guardrail/__init__ (module
    docstring, IMPORTS): the real package where it imports, else a package
    entry made from its path, which runs no __init__."""
    try:
        import guardrail                                           # noqa: F401
    except ImportError:
        import types
        pkg = types.ModuleType("guardrail")
        pkg.__path__ = [str(ROOT / "guardrail")]
        pkg.__doc__ = ("guardrail, registered by path by demo/vla_server_foreign.py: its "
                       "__init__ (the Shield) could not import in this environment")
        sys.modules["guardrail"] = pkg
    from guardrail import aerialvla_codec
    return aerialvla_codec


C = _import_codec()
import vla_server_v2 as S                                            # noqa: E402

# the families this server serves: not a legacy name (aerialvla_codec)
FAMILIES = tuple(f for f in C.FOREIGN_FAMILIES if f not in C.LEGACY_FOREIGN_FAMILIES)
MAPPING_RULES = {"dronecats": "dronecats_go_rotate/1", "racevla": "racevla_velocity/1",
                 "aiotvla": "aiotvla_step/1", "cognitivedrone": "cognitivedrone_velocity4/1",
                 "bitvla": "bitvla_chunk_velocity4/1"}
QUANTIZE_RULE = ("nearest bin, round((v - lo) / (hi - lo) * 98), after clipping to the codec's "
                 "range; the client decodes the bin's lower edge, so the flown step is within "
                 "half a bin of the requested one")
NATIVE_OUTPUT = {
    "dronecats": ('one JSON object: {"action":"go","point":[x,y] (0..1000 grid),"depth_m":d '
                  '(canonical)}, {"action":"rotate","angle_deg":a (+ right)}, '
                  '{"action":"think"}, {"action":"finished"}'),
    "racevla": ("7 OpenVLA action tokens -> 7 un-normalised floats; vx, vy, vz = a[0..2], "
                "delta_yaw = a[5] (server.py:43-50)"),
    "aiotvla": ("three distributions over its own grids (training/aiotvla/core.GRIDS), "
                "decoded to fwd_m, down_m, dpsi_rad over the label horizon (core.decode), "
                "plus visible_p and bearing_rad (training signals, not flown)"),
    "cognitivedrone": ("4 (or 7) OpenVLA action tokens -> un-normalised floats; vx, vy, vz, "
                       "omega = a[0..3] (a[0, 1, 2, 5] for 7-D statistics)"),
    "bitvla": ("an action chunk, NUM_ACTIONS_CHUNK rows of 7 un-normalised floats "
               "(predict_action with its L1 action head); row 0 flown: a[0..2], a[5]"),
}
# The upstream sources this server's input and mapping were written from
# (module docstring), as read on 2026-10-27. The weights that run are pinned
# by weights_sha256 and the local download's revision (identity `base`).
UPSTREAM = {
    "dronecats": {"model": "naver-ai/DroneCATS-Cosmos3-Edge-2B",
                  "revision": "e9004010f3a56060b72259f8c1eb966bc2cc8a22",
                  "base_model": "nvidia/Cosmos3-Edge", "license": "OpenMDW-1.1",
                  "paper": "arXiv 2609.01404 (Sec. 2, Appendix A.2, C)",
                  "code": "github.com/naver-ai/DroneCATS (benchmark code not released)"},
    "racevla": {"model": "SerValera/RaceVLA_models drone6_all",
                "revision": "d14f98f99c045cb51fa598b3086470d30222437a",
                "base_model": "openvla/openvla-7b (full fine-tune, merged)",
                "license": None, "paper": "arXiv 2503.02572",
                "code": ("github.com/SerValera/RaceVLA@46f7e27a206d3bf7adb247ba8cda586377a8172a "
                         "server/server.py, drone/vla_ws/src/vlm_drone/scripts/drone.py")},
    "aiotvla": {"model": "AIOT-VLA (this repository: training/aiotvla)", "revision": None,
                "base_model": "google/owlvit-base-patch32 (frozen) + a trained head",
                "license": None, "paper": None, "code": "training/aiotvla"},
    "cognitivedrone": {"model": None, "revision": None,
                       "base_model": "openvla/openvla-7b (fine-tune)", "license": None,
                       "paper": "arXiv 2503.01378",
                       "code": ("cognitivedrone.github.io: dataset huggingface "
                                "ArtemLykov/cognitiveDrone_dataset, github.com/SerValera/"
                                "docker_CognitiveDrone_DataCollector; no model weights "
                                "published (checked 2026-11-17)")},
    "bitvla": {"model": "hongyuw/ft-bitvla-bitsiglipL-224px-<libero suite>-bf16",
               "revision": None, "base_model": "hongyuw/bitvla-bitsiglipL-224px-bf16 "
               "(BitNet b1.58 2B4T + ternary SigLIP-L)", "license": "MIT",
               "paper": "arXiv 2506.07530",
               "code": "github.com/ustcwhy/BitVLA@a8d62df (openvla-oft fork: "
                       "bitvla/model/bitvla_for_action_prediction.py, the class its evaluator "
                       "runs; not the checkpoint's stale copy)"},
}
# What a family's download must hold before serve loads anything (module
# docstring, COGNITIVEDRONE AND BITVLA): its absence is "weights not
# obtained", said by name. A trailing * is a glob that must match a file.
REQUIRED_FILES = {
    "cognitivedrone": ("config.json", "model.safetensors.index.json",
                       "dataset_statistics.json"),
    "bitvla": ("config.json", "model.safetensors.index.json", "dataset_statistics.json",
               "bitvla_for_action_prediction.py", "action_head--*.pt"),
}
# BitVLA's config: in its identity digest (weight_files). The model code that
# runs is BitVLA's repository's, not the checkpoint's stale copy (BitVLAModel):
# its sha256 is in the identity's facts (`code`), not in this digest
BITVLA_CODE_FILES = ("config.json",)
# --fake-native (a scripted stand-in, no GPU) needs only the statistics the
# family's reader is built from, as RaceVLA's stand-in does
FAKE_REQUIRED_FILES = ("dataset_statistics.json",)


def missing_files(family: str, weights_dir: str | Path, fake: bool = False) -> list[str]:
    """The REQUIRED_FILES of `family` not in `weights_dir` (all of them when
    the folder does not exist); [] for a family with no list. fake (the
    --fake-native stand-in): only FAKE_REQUIRED_FILES of that list."""
    d = Path(weights_dir)
    out = []
    names = REQUIRED_FILES.get(family, ())
    if fake:
        names = tuple(n for n in names if n in FAKE_REQUIRED_FILES)
    for name in names:
        ok = (any(d.glob(name)) if "*" in name else (d / name).is_file()) if d.is_dir() \
            else False
        if not ok:
            out.append(name)
    return out
HISTORY_GAP_S = 5.0
MAX_HISTORY = 5                  # the user prompt: "Your last 5 actions"
MAX_SESSIONS = 64                # connections whose history is kept


# --------------------------------------------------------------------------- #
# The step text: a continuous step -> the codec's "FF DD YY" (+ " LAND")
# --------------------------------------------------------------------------- #
def quantize_nearest(value: float, axis: str) -> int:
    """The bin whose lower edge (the client's decode) is nearest `value`,
    after clipping to the axis range (module docstring, THE STEP TEXT)."""
    lo, hi = C.axis_range(axis)
    v = min(max(float(value), lo), hi)
    return int(math.floor((v - lo) / (hi - lo) * C.MAX_BIN + 0.5))


def encode_step(fwd_m: float, down_m: float, dpsi_rad: float, land: bool = False,
                right_m: float | None = None) -> dict:
    """A continuous step in metres and radians -> {"text" (the step text with
    the EOS marker, what parse_action reads), "bins", "requested", "clipped"
    (the axes outside the codec's range), "flown" (the step the bins decode
    to), "land"}. ValueError for a value that is not a finite number. With
    right_m, a lateral step: four bins (codec RIGHT_RANGE), read with
    parse_action(lateral=True)."""
    req = {"fwd_m": fwd_m, "down_m": down_m, "dpsi_rad": dpsi_rad}
    if right_m is not None:
        req["right_m"] = right_m
    for k, v in req.items():
        if not C._finite_number(v):
            raise ValueError(f"{k} {v!r} is not a finite number")
        req[k] = float(v)
    axes = C.LATERAL_AXES if right_m is not None else C.AXES
    clipped = [k for k in axes if not C.axis_range(k)[0] <= req[k] <= C.axis_range(k)[1]]
    bins = tuple(quantize_nearest(req[k], k) for k in axes)
    return {"text": C.action_text(bins, land=bool(land)) + C.EOS_TEXT, "bins": list(bins),
            "requested": req, "clipped": clipped, "flown": C.bins_to_step(bins).to_dict(),
            "land": bool(land)}


# --------------------------------------------------------------------------- #
# The camera
# --------------------------------------------------------------------------- #
def intrinsics(width: int, height: int, hfov_deg: float) -> dict:
    """A pinhole camera of `hfov_deg` over a width x height image: square
    pixels, principal point at the centre (the paper's A.2), k = fx / W =
    1 / (2 tan(hfov/2)) (the card's k; 0.5 at 90 deg; rounded to 12 places so
    float noise in tan(45 deg) does not reach fx)."""
    w, h = int(width), int(height)
    if w <= 0 or h <= 0:
        raise ValueError(f"image size {w}x{h}")
    if not (C._finite_number(hfov_deg) and 0.0 < float(hfov_deg) < 180.0):
        raise ValueError(f"hfov_deg {hfov_deg!r} is not in (0, 180)")
    k = round(0.5 / math.tan(math.radians(float(hfov_deg)) / 2.0), 12)
    fx = k * w
    return {"width": w, "height": h, "hfov_deg": float(hfov_deg), "k": k, "fx": fx, "fy": fx,
            "cx": w / 2.0, "cy": h / 2.0}


def camera_aux(intr: dict) -> str:
    """The card's camera_aux string: json.dumps({"width", "height", "fx",
    "fy"}) with fx = fy = round(k * w, 2)."""
    fx = round(intr["k"] * intr["width"], 2)
    return json.dumps({"width": intr["width"], "height": intr["height"], "fx": fx, "fy": fx})


def model_size(w: int, h: int, max_width: int) -> tuple[int, int]:
    """The card's downscale: wider than max_width -> (max_width, int(h *
    max_width / w)); else unchanged."""
    w, h = int(w), int(h)
    if w <= max_width:
        return w, h
    return int(max_width), int(h * max_width / w)


def image_sha256(img) -> str:
    """SHA-256 of the RGB8 bytes the model's processor is given."""
    return hashlib.sha256(img.convert("RGB").tobytes()).hexdigest()


def _decode_front(req: dict):
    return C.decode_image_b64(req["front_jpg_b64"], "front_jpg_b64")


# --------------------------------------------------------------------------- #
# The command, from the object words
# --------------------------------------------------------------------------- #
DRONECATS_COMMAND = "go to {target}"
RACEVLA_INSTRUCTION = "fly to {target}"
_ARTICLE = re.compile(r"^(?:a|an|the)\s+", re.I)


def target_words(object_text: str) -> str:
    """"a red car" -> "the red car": the object words as a referring
    expression (the paper's "go to the black SUV"). CodecError
    (ERR_BAD_OBJECT) for empty words: there is nothing to go to."""
    t = (object_text or "").strip() if isinstance(object_text, str) else ""
    t = _ARTICLE.sub("", t)
    if not t:
        raise C.CodecError(C.ERR_BAD_OBJECT, "the object words are empty: a foreign model's "
                                             "command names its target")
    return "the " + t


def command_text(object_text: str, template: str, allow_fixed: bool = False) -> str:
    """The template with {target} = target_words(object_text). ValueError for
    a template whose only field is not {target} - or, unless `allow_fixed`
    (a fixed instruction, RaceVLA's "Fly through the gates..."), one with no
    field at all."""
    fields = [f for _, f, _, _ in string.Formatter().parse(template) if f is not None]
    if fields not in (["target"], [] if allow_fixed else ["target"]):
        raise ValueError(f"command template {template!r}: its one field is {{target}}")
    if not fields:
        return template
    return template.format(target=target_words(object_text))


# --------------------------------------------------------------------------- #
# DroneCATS: its output, read strictly, and its mapping
# --------------------------------------------------------------------------- #
DRONECATS_ACTIONS = ("go", "rotate", "think", "finished")
PLAN_FIELDS = ("target_in_view", "target_match", "closing_in", "current_frame",
               "action_planning")
ROTATE_CLAMP_DEG = 90.0          # the paper's parser clamps a rotate to +-90 deg
DEPTH_MAX = 200.0                # plan_response_schema.json depth_m maximum
FIRST_STEP_HISTORY = "(none yet \u2014 this is the first step)"


def _no_constant(name):
    raise ValueError(f"{name} is not a number")


def _number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def parse_dronecats(text: Any) -> dict:
    """The model's decoded text -> {"ok", "action", "reason", "plan",
    "clamped", "unknown_keys"}. Accepted: exactly one JSON object (surrounding
    whitespace only) whose "action" is go / rotate / think / finished; go
    with "point" two numbers in 0..1000 and "depth_m" a number in 0..200
    (plan_response_schema.json), rotate with a number "angle_deg", clamped to
    +-90 (recorded in `clamped`). NaN and Infinity are refused. The planning
    fields a reply after a THINK carries are recorded in `plan`."""
    out: dict[str, Any] = {"ok": False, "action": None, "reason": None, "plan": None,
                           "clamped": [], "unknown_keys": []}
    if not isinstance(text, str):
        out["reason"] = f"not text ({type(text).__name__})"
        return out
    body = text.strip()
    if not body:
        out["reason"] = "empty"
        return out
    try:
        obj = json.loads(body, parse_constant=_no_constant)
    except (ValueError, RecursionError) as exc:
        out["reason"] = f"not one JSON object ({type(exc).__name__}: {exc})"
        return out
    if not isinstance(obj, dict):
        out["reason"] = f"a JSON {type(obj).__name__}, not an object"
        return out
    act = obj.get("action")
    if act not in DRONECATS_ACTIONS:
        out["reason"] = f"action {act!r} is not one of {list(DRONECATS_ACTIONS)}"
        return out
    action: dict[str, Any] = {"action": act}
    if act == "go":
        pt, d = obj.get("point"), obj.get("depth_m")
        if not (isinstance(pt, list) and len(pt) == 2 and all(_number(v) for v in pt)):
            out["reason"] = f"go point {pt!r} is not two numbers"
            return out
        if not all(0 <= v <= 1000 for v in pt):
            out["reason"] = f"go point {pt!r} is outside the 0..1000 grid"
            return out
        if not (_number(d) and 0 <= d <= DEPTH_MAX):
            out["reason"] = f"go depth_m {d!r} is not a number in 0..{DEPTH_MAX:g}"
            return out
        action.update({"point": [pt[0], pt[1]], "depth_m": d})
    elif act == "rotate":
        a = obj.get("angle_deg")
        if not _number(a):
            out["reason"] = f"rotate angle_deg {a!r} is not a number"
            return out
        if abs(a) > ROTATE_CLAMP_DEG:
            a = math.copysign(ROTATE_CLAMP_DEG, a)
            out["clamped"].append("angle_deg")
        action["angle_deg"] = a
    plan = {k: obj[k] for k in PLAN_FIELDS if k in obj}
    known = {"action", "point", "depth_m", "angle_deg", *PLAN_FIELDS}
    out.update({"ok": True, "action": action, "plan": plan or None,
                "unknown_keys": sorted(str(k) for k in obj if k not in known)})
    return out


@dataclass(frozen=True)
class GoExecutor:
    """How a go becomes a step (module docstring, DRONECATS OUTPUT -> STEP):
    the step cap (m), the near band (below near_m metres of depth, x
    near_scale), the stop band (below stop_m, x0), the altitude hold (|down|
    below hold_frac of the horizontal distance). None: not applied."""
    name: str
    step_cap_m: float | None
    near_m: float | None
    near_scale: float
    stop_m: float | None
    hold_frac: float | None

    def as_dict(self) -> dict:
        return asdict(self)


# The paper's simulated controller (arXiv 2609.01404, A.2): "held for at most
# 2.5 s at up to 1.2 m/s, so one step moves at most 3 m"; "Under 5 m the step
# is scaled by 0.6, and under 2 m it is scaled to zero"; altitude held under
# 0.15 of the horizontal distance.
PAPER_EXECUTOR = GoExecutor("paper", 3.0, 5.0, 0.6, 2.0, 0.15)
DIRECT_EXECUTOR = GoExecutor("direct", None, None, 1.0, None, None)
EXECUTORS = {"paper": PAPER_EXECUTOR, "direct": DIRECT_EXECUTOR}


def map_dronecats(action: dict, intr: dict, pitch_deg: float = 0.0,
                  executor: GoExecutor = PAPER_EXECUTOR) -> dict:
    """A parsed DroneCATS action -> {"kind", "fwd_m", "down_m", "dpsi_rad",
    "land", "geometry"} (continuous, before the codec's clip; module
    docstring, OUTPUT -> STEP)."""
    kind = action["action"]
    zero = {"kind": kind, "fwd_m": 0.0, "down_m": 0.0, "dpsi_rad": 0.0, "land": False,
            "geometry": None}
    if kind == "finished":
        return {**zero, "land": True}
    if kind == "think":
        return zero
    if kind == "rotate":
        return {**zero, "dpsi_rad": math.radians(float(action["angle_deg"])),
                "geometry": {"angle_deg": action["angle_deg"]}}
    if kind != "go":
        raise ValueError(f"not a DroneCATS action: {action!r}")
    x, y = (float(v) for v in action["point"])
    d_canon = float(action["depth_m"])
    depth = d_canon * intr["k"]                     # metres along the optical axis
    px, py = x * intr["width"] / 1000.0, y * intr["height"] / 1000.0
    right = (px - intr["cx"]) / intr["fx"] * depth
    down_cam = (py - intr["cy"]) / intr["fy"] * depth
    p = math.radians(float(pitch_deg))
    fwd_l = depth * math.cos(p) + down_cam * math.sin(p)
    down_l = -depth * math.sin(p) + down_cam * math.cos(p)
    bearing = math.atan2(right, fwd_l)
    horiz = math.hypot(fwd_l, right)
    held = executor.hold_frac is not None and abs(down_l) < executor.hold_frac * horiz
    v_down = 0.0 if held else down_l
    norm = math.hypot(horiz, v_down)
    cap = (1.0 if executor.step_cap_m is None or norm <= executor.step_cap_m
           else executor.step_cap_m / norm)
    band = 1.0
    if executor.stop_m is not None and depth < executor.stop_m:
        band = 0.0
    elif executor.near_m is not None and depth < executor.near_m:
        band = executor.near_scale
    geo = {"depth_canonical": d_canon, "k": intr["k"], "depth_axis_m": depth,
           "pixel": [px, py], "camera_m": {"right": right, "down": down_cam, "forward": depth},
           "pitch_deg": float(pitch_deg), "forward_m": fwd_l, "right_m": right, "down_m": down_l,
           "horizontal_m": horiz, "bearing_rad": bearing,
           "elevation_rad": math.atan2(down_l, horiz), "range_m": math.hypot(horiz, down_l),
           "altitude_held": held, "cap_scale": cap, "band_scale": band,
           "executor": executor.name}
    return {"kind": "go", "fwd_m": horiz * cap * band, "down_m": v_down * cap * band,
            "dpsi_rad": bearing, "land": False, "geometry": geo}


def _num_text(v) -> str:
    v = float(v)
    return str(int(v)) if v.is_integer() else f"{v:g}"


def history_line(action: dict) -> str:
    """One action as the card's history writes it: "GO x=402 y=656
    depth=3.2m", "ROTATE angle=-90deg", "THINK", "FINISHED"."""
    a = action["action"]
    if a == "go":
        x, y = action["point"]
        return f"GO x={_num_text(x)} y={_num_text(y)} depth={float(action['depth_m']):.1f}m"
    if a == "rotate":
        return f"ROTATE angle={_num_text(action['angle_deg'])}deg"
    return a.upper()


def history_text(entries: list[dict]) -> str:
    """The {history} of the user prompt from [{"action", "t"}, ...], oldest
    first (at most MAX_HISTORY): each "done" with the time to the next
    capture, the last "in progress", or FIRST_STEP_HISTORY when empty."""
    if not entries:
        return FIRST_STEP_HISTORY
    n = len(entries)
    lines = []
    for i, e in enumerate(entries):
        tag = ("[in progress]  <- latest" if i == n - 1
               else f"[done, {float(entries[i + 1]['t']) - float(e['t']):.1f}s]")
        lines.append(f"  step {i + 1} of {n}: {history_line(e['action'])}  {tag}")
    return "\n".join(lines)


def dronecats_messages(system_tpl: str, user_tpl: str, size: tuple[int, int], instruction: str,
                       history: str, aux: str) -> list[dict]:
    """The card's chat messages, the image entry without its pixels (the
    backend inserts the frame): system_prompt.txt formatted with the frame
    size and its quarter, user_prompt.txt with the command and the history,
    then {"type": "image", "camera_aux": aux}."""
    w, h = size
    return [{"role": "system", "content": [{"type": "text", "text": system_tpl.format(
                frame_w=w, frame_h=h, quarter_x=w // 4, quarter_y=h // 4)}]},
            {"role": "user", "content": [
                {"type": "text", "text": user_tpl.format(instruction=instruction,
                                                         history=history)},
                {"type": "image", "camera_aux": aux}]}]


def _sha_text(t: str) -> str:
    return hashlib.sha256(t.encode("utf-8")).hexdigest()


class DroneCATSFamily:
    """DroneCATS's input, reader and mapping (module docstring). `executor`
    is "paper" / "direct" or a GoExecutor."""
    name = "dronecats"
    history = True

    def __init__(self, system_prompt: str, user_prompt: str, *, command: str = DRONECATS_COMMAND,
                 executor: Any = "paper", max_width: int = 640, max_new_tokens: int = 128,
                 plan_max_new_tokens: int = 1024, prompt_files: dict | None = None):
        for tpl, need in ((system_prompt, {"frame_w", "frame_h", "quarter_x", "quarter_y"}),
                          (user_prompt, {"instruction", "history"})):
            got = {f for _, f, _, _ in string.Formatter().parse(tpl) if f}
            if not need <= got:
                raise ValueError(f"a DroneCATS prompt template lacks {sorted(need - got)}")
        command_text("a car", command)                 # refuses a bad template now
        self.system_prompt, self.user_prompt, self.command = system_prompt, user_prompt, command
        self.executor = EXECUTORS[executor] if isinstance(executor, str) else executor
        if not isinstance(self.executor, GoExecutor):
            raise ValueError(f"go executor {executor!r} is not one of {list(EXECUTORS)}")
        if int(max_width) <= 0 or int(max_new_tokens) <= 0 or int(plan_max_new_tokens) <= 0:
            raise ValueError("max_width and the token limits must be positive")
        self.max_width = int(max_width)
        self.max_new_tokens = int(max_new_tokens)
        self.plan_max_new_tokens = int(plan_max_new_tokens)
        self.prompt_files = dict(prompt_files or {})

    @classmethod
    def from_dir(cls, weights_dir: str | Path, **kw) -> "DroneCATSFamily":
        """The prompt files of a download, verbatim (the card: "Use the prompt
        files as they are")."""
        d = Path(weights_dir) / "prompts"
        texts, files = {}, {}
        for k in ("system_prompt", "user_prompt"):
            p = d / f"{k}.txt"
            texts[k] = p.read_text(encoding="utf-8")
            files[p.name] = _sha_text(texts[k])
        return cls(texts["system_prompt"], texts["user_prompt"], prompt_files=files, **kw)

    def prepare(self, img) -> tuple[Any, dict]:
        """The frame at most max_width wide, the card's BOX downscale."""
        w, h = img.size
        size = model_size(w, h, self.max_width)
        if size == (w, h):
            return img, {"resized": False}
        from PIL import Image
        return img.resize(size, getattr(Image, "Resampling", Image).BOX), \
            {"resized": True, "resample": "box"}

    def inputs(self, req: dict, intr: dict, history: list[dict]) -> dict:
        cmd = command_text(req["object"], self.command)
        hist = history_text(history[-MAX_HISTORY:])
        aux = camera_aux(intr)
        after_think = bool(history) and history[-1]["action"]["action"] == "think"
        return {"messages": dronecats_messages(self.system_prompt, self.user_prompt,
                                               (intr["width"], intr["height"]), cmd, hist, aux),
                "command": cmd, "history": hist, "camera_aux": aux,
                "max_new_tokens": self.plan_max_new_tokens if after_think else self.max_new_tokens}

    def parse(self, g: dict) -> dict:
        nat = parse_dronecats(g.get("raw"))
        nat["text"] = g.get("raw") if isinstance(g.get("raw"), str) else repr(g.get("raw"))
        return nat

    def map(self, action: dict, intr: dict, pitch_deg: float = 0.0) -> dict:
        return map_dronecats(action, intr, pitch_deg=pitch_deg, executor=self.executor)

    def mapping_params(self) -> dict:
        return {"executor": self.executor.as_dict()}

    def describe(self) -> dict:
        return {"command": self.command, "executor": self.executor.as_dict(),
                "max_width": self.max_width, "max_new_tokens": self.max_new_tokens,
                "plan_max_new_tokens": self.plan_max_new_tokens, "history_max": MAX_HISTORY,
                "prompt_files_sha256": self.prompt_files}


# --------------------------------------------------------------------------- #
# RaceVLA: OpenVLA's action tokens, un-normalised, and its mapping
# --------------------------------------------------------------------------- #
RACEVLA_PROMPT = "In: What action should the robot take to {instruction}?\nOut:"
# drone.py:37-39 (vel_l_xy, vel_k_z, yaw_k) as prepare_vel applies them (66-71)
RACEVLA_GAINS = {"xy": 1.875, "z": 0.5, "yaw": 1.5}
OPENVLA_VOCAB_SIZE = 32000        # config text vocab 32064 - pad_to_multiple_of 64
OPENVLA_N_BINS = 256              # config n_action_bins
OPENVLA_EMPTY_TOKEN = 29871       # predict_action appends it after "Out:"
ACTION_DIM = 7


def bin_centers(n_bins: int = OPENVLA_N_BINS) -> list[float]:
    """modeling_prismatic.py: bins = linspace(-1, 1, n_bins), centres the
    midpoints (n_bins - 1 of them)."""
    step = 2.0 / (n_bins - 1)
    bins = [-1.0 + i * step for i in range(n_bins - 1)] + [1.0]
    return [(bins[i] + bins[i + 1]) / 2.0 for i in range(n_bins - 1)]


def tokens_to_normalized(tokens, vocab_size: int = OPENVLA_VOCAB_SIZE,
                         n_bins: int = OPENVLA_N_BINS) -> list[float]:
    """predict_action: bin = vocab_size - token - 1, clipped to the centres,
    -> the centre (normalised, -1..1)."""
    c = bin_centers(n_bins)
    return [c[min(max(vocab_size - int(t) - 1, 0), len(c) - 1)] for t in tokens]


def unnormalize(normalized, stats: dict) -> list[float]:
    """predict_action's un-normalisation: 0.5 (n + 1)(q99 - q01) + q01 where
    the mask is true (all true without one), n where it is false."""
    q01, q99 = stats["q01"], stats["q99"]
    mask = stats.get("mask") or [True] * len(q01)
    return [0.5 * (float(n) + 1.0) * (hi - lo) + lo if m else float(n)
            for n, lo, hi, m in zip(normalized, q01, q99, mask)]


def load_action_stats(path: str | Path, key: str | None = None,
                      dims: tuple[int, ...] = (ACTION_DIM,)) -> tuple[str, dict]:
    """(the unnorm key, its action statistics {"q01", "q99", "mask"}) from a
    dataset_statistics.json: the file's only key, or `key`, which must be in
    it (predict_action's _check_unnorm_key), of one of the dimensions `dims`
    (RaceVLA's 7; CognitiveDrone's 4 or 7). ValueError otherwise."""
    p = Path(path)
    doc = json.loads(p.read_text(encoding="utf-8"))
    keys = sorted(doc) if isinstance(doc, dict) else []
    if key is None:
        if len(keys) != 1:
            raise ValueError(f"{p} has unnorm keys {keys!r}: name one (--unnorm-key)")
        key = keys[0]
    elif key not in keys:
        raise ValueError(f"unnorm key {key!r} is not one of {p}'s {keys!r}")
    act = (doc[key] or {}).get("action") if isinstance(doc[key], dict) else None
    try:
        q01 = [float(v) for v in act["q01"]]
        q99 = [float(v) for v in act["q99"]]
        mask = [bool(v) for v in act.get("mask") or [True] * len(q01)]
    except (TypeError, KeyError, ValueError):
        raise ValueError(f"{p}[{key!r}].action has no q01 / q99 lists") from None
    if not (len(q01) == len(q99) == len(mask) and len(q01) in dims):
        raise ValueError(f"{p}[{key!r}].action is not {' or '.join(map(str, dims))}"
                         f"-dimensional")
    return key, {"q01": q01, "q99": q99, "mask": mask}


def map_racevla(a, horizon_s: float = 1.0, gains: dict = RACEVLA_GAINS) -> dict:
    """RaceVLA's un-normalised action -> {"kind": "velocity", "fwd_m",
    "down_m", "dpsi_rad", "land", "geometry"} (module docstring, RACEVLA
    OUTPUT -> STEP): the drone code's velocities over the horizon."""
    a = [float(v) for v in a]
    vx, vy, vz, dyaw = a[0], a[1], a[2], a[5]
    fwd_v, left_v = gains["xy"] * vx, gains["xy"] * vy
    climb, rate = gains["z"] * vz, gains["yaw"] * dyaw
    t = float(horizon_s)
    geo = {"vx": vx, "vy": vy, "vz": vz, "delta_yaw": dyaw, "unused": {"3": a[3], "4": a[4],
                                                                       "6": a[6]},
           "gains": dict(gains), "forward_mps": fwd_v, "left_mps": left_v, "climb_mps": climb,
           "yaw_rate_ccw_rad_s": rate, "horizon_s": t, "lateral_left_m_dropped": left_v * t}
    return {"kind": "velocity", "fwd_m": fwd_v * t, "down_m": -climb * t, "dpsi_rad": -rate * t,
            "land": False, "geometry": geo}


class RaceVLAFamily:
    """RaceVLA's input, reader and mapping (module docstring)."""
    name = "racevla"
    history = False

    def __init__(self, stats: dict, unnorm_key: str, *, instruction: str = RACEVLA_INSTRUCTION,
                 horizon_s: float = 1.0, gains: dict = RACEVLA_GAINS, gray: bool = True,
                 vocab_size: int = OPENVLA_VOCAB_SIZE, n_bins: int = OPENVLA_N_BINS):
        command_text("a car", instruction, allow_fixed=True)      # refuses a bad template now
        if not (C._finite_number(horizon_s) and float(horizon_s) > 0):
            raise ValueError(f"horizon_s {horizon_s!r} must be a positive number of seconds")
        self.stats, self.unnorm_key = stats, unnorm_key
        self.instruction, self.horizon_s = instruction, float(horizon_s)
        self.gains, self.gray = dict(gains), bool(gray)
        self.vocab_size, self.n_bins = int(vocab_size), int(n_bins)

    def prepare(self, img) -> tuple[Any, dict]:
        """Grey, replicated to RGB (the T265 fisheye1 stream is monochrome),
        unless the family keeps the colour."""
        if not self.gray:
            return img, {"gray": False}
        return img.convert("L").convert("RGB"), {"gray": True}

    def inputs(self, req: dict, intr: dict, history: list[dict]) -> dict:
        ins = command_text(req["object"], self.instruction, allow_fixed=True)
        return {"prompt": RACEVLA_PROMPT.format(instruction=ins), "instruction": ins,
                "max_new_tokens": ACTION_DIM}

    def parse(self, g: dict) -> dict:
        raw = g.get("raw")
        out: dict[str, Any] = {"ok": False, "action": None, "reason": None,
                               "tokens": raw if isinstance(raw, list) else None,
                               "unnorm_key": self.unnorm_key,
                               "text": " ".join(str(t) for t in raw) if isinstance(raw, list)
                               else repr(raw)}
        if not (isinstance(raw, list) and len(raw) == ACTION_DIM
                and all(type(t) is int for t in raw)):
            out["reason"] = f"not {ACTION_DIM} integer action tokens: {raw!r}"
            return out
        lo = self.vocab_size - self.n_bins
        n = tokens_to_normalized(raw, self.vocab_size, self.n_bins)
        out.update({"ok": True, "action": {"action": unnormalize(n, self.stats), "normalized": n},
                    "tokens_outside_action_bins": sum(1 for t in raw
                                                      if not lo <= t < self.vocab_size)})
        return out

    def map(self, action: dict, intr: dict, pitch_deg: float = 0.0) -> dict:
        return map_racevla(action["action"], self.horizon_s, self.gains)

    def mapping_params(self) -> dict:
        return {"horizon_s": self.horizon_s, "gains": dict(self.gains)}

    def describe(self) -> dict:
        return {"instruction": self.instruction, "prompt": RACEVLA_PROMPT,
                "unnorm_key": self.unnorm_key, "stats": self.stats, "horizon_s": self.horizon_s,
                "gains": dict(self.gains), "gray": self.gray, "vocab_size": self.vocab_size,
                "n_bins": self.n_bins}


class AIOTVLAFamily:
    """The lab's own model (training/aiotvla): its input is the VLAFront frame
    as sent (256 x 256, no resize), the object words as the phrase its
    backbone grounds, and the capture's time and pose (its history ring and
    proprio, kept by AIOTVLAModel). Its answer is already a step over the
    label horizon, so the mapping is the identity (rule aiotvla_step/1); the
    compass phrase, the hint source and the down frame are ignored, as for
    the other foreign families.

    THE CSP SLOT (2026-11-18, WP4-15; guardrail/vla_prefix.py). The object
    words are the model's only text, so a CSP arm ("csp" / "neutral") puts
    its text in front of them, joined by one space: the grounding query and
    the text-embedding token both read "<csp text> <object words>". Its
    contrast phrases stay the object words' (core.CONTRAST is keyed by
    them). The whole query must fit the backbone's text window
    (AIOTVLAModel.check_inputs); an over-long one is refused, never
    truncated: at the tokenizer a cut would drop the object words, the
    query's end. The model was never trained with a prefix."""
    name = "aiotvla"
    history = False           # the model keeps its own ring of frames, not of actions
    csp_slot = True

    def __init__(self, horizon_s: float):
        if not (C._finite_number(horizon_s) and float(horizon_s) > 0):
            raise ValueError(f"horizon_s {horizon_s!r} must be a positive number of seconds")
        self.horizon_s = float(horizon_s)

    def prepare(self, img) -> tuple[Any, dict]:
        return img.convert("RGB"), {}

    def inputs(self, req: dict, intr: dict, history: list[dict]) -> dict:
        obj = req["object"]
        out = {"instruction": obj, "t_capture": float(req["t_capture"]),
               "pose": dict(req["pose"])}
        if req.get("csp_mode", "off") != "off":
            # validated by the codec (validate_request): one line, non-empty
            text = req["csp_text"].strip()
            out.update(instruction=f"{text} {obj}", object=obj, csp_mode=req["csp_mode"],
                       csp_sha256=hashlib.sha256(text.encode("utf-8")).hexdigest())
        return out

    def parse(self, g: dict) -> dict:
        raw = g.get("raw")
        out: dict[str, Any] = {"ok": False, "action": None, "reason": None,
                               "text": json.dumps(raw, sort_keys=True, default=repr)}
        if not (isinstance(raw, dict) and all(C._finite_number(raw.get(k)) for k in C.AXES)):
            out["reason"] = f"not a finite step {list(C.AXES)}: {raw!r}"
            return out
        out.update({"ok": True, "action": dict(raw)})
        return out

    def map(self, action: dict, intr: dict, pitch_deg: float = 0.0) -> dict:
        geo = {k: action.get(k) for k in ("visible_p", "bearing_rad", "slots_valid",
                                           "history_reset", "memory")}
        out = {"kind": "step", "fwd_m": float(action["fwd_m"]),
               "down_m": float(action["down_m"]), "dpsi_rad": float(action["dpsi_rad"]),
               "land": False, "geometry": {**geo, "horizon_s": self.horizon_s}}
        if action.get("right_m") is not None:
            # a v7 checkpoint's lateral axis (training/aiotvla/core.py LATERAL):
            # a lateral step, four bins
            out["right_m"] = float(action["right_m"])
        return out

    def mapping_params(self) -> dict:
        return {"horizon_s": self.horizon_s}

    def describe(self) -> dict:
        return {"horizon_s": self.horizon_s, "input": "VLAFront frame + object words + pose"}


# --------------------------------------------------------------------------- #
# CognitiveDrone and BitVLA: the 4-D velocity reading (module docstring,
# COGNITIVEDRONE AND BITVLA)
# --------------------------------------------------------------------------- #
COGNITIVEDRONE_INSTRUCTION = "navigate to {target}"   # the paper's "Navigate to the gate ..."
BITVLA_INSTRUCTION = "fly to {target}"
# BitVLA's own input, as its LIBERO evaluator builds it (2026-11-22, first
# real load on the AGX Orin; github.com/ustcwhy/BitVLA@a8d62df openvla-oft/
# experiments/robot/bitnet_utils.get_bitnet_vla_action, bitvla/constants.py,
# ft_script/ft_bitvla_libero_*.sh). The user turn after llava_to_openai: one
# image token per camera, the proprio slot, the question; then the
# tokenizer's chat template, and each image token repeated once per patch
# ((224 / 14)^2 = 256). NOT OpenVLA's "In: ... Out:" prompt, which carries no
# image token, so the remote code's image/token count check refuses it.
BITVLA_IMAGE_TOKEN = "<|image_pad|>"
BITVLA_USER_TEXT = "{images}<proprio_pad>What action should the robot take to {instruction}?"
# the LIBERO fine-tunes take two cameras (--num_images_in_input 2: third
# person + wrist); a drone has one, so its frame fills both slots
BITVLA_N_IMAGES = 2
BITVLA_IMAGE_SIZE = 224
# prepare_images_for_vla: resize to 224 (lanczos), then centre crop of 0.9
# of the area resized back to 224 (--image_aug True at training: the
# evaluator's center_crop), done here with Pillow instead of TensorFlow
BITVLA_CROP_AREA = 0.9
# bitvla/constants.py BITNET_*: what the evaluator passes to set_constant
BITVLA_TOKEN_IDS = {"image_token_idx": 128010, "proprio_pad_idx": 128011, "ignore_idx": -100,
                    "action_token_begin_idx": 128011, "stop_index": 128001}


def bitvla_user_text(instruction: str, n_images: int = BITVLA_N_IMAGES) -> str:
    """The user turn BitVLA's evaluator sends (before the chat template):
    "<image>\\n" per camera, which llava_to_openai turns into one
    BITVLA_IMAGE_TOKEN each, the proprio slot and the question, lower case."""
    if not (isinstance(n_images, int) and n_images >= 1):
        raise ValueError(f"n_images {n_images!r} must be a positive integer")
    return BITVLA_USER_TEXT.format(images=BITVLA_IMAGE_TOKEN * n_images,
                                   instruction=str(instruction).lower())


def bitvla_expand_images(templated: str, per_image: int, n_images: int) -> str:
    """Each of the first n_images image tokens in the templated prompt ->
    per_image of them (get_bitnet_vla_action's placeholder loop). ValueError
    when the prompt does not hold exactly n_images of them."""
    found = templated.count(BITVLA_IMAGE_TOKEN)
    if found != n_images:
        raise ValueError(f"{found} image tokens in the prompt, not {n_images}")
    return templated.replace(BITVLA_IMAGE_TOKEN, BITVLA_IMAGE_TOKEN * int(per_image))


def bitvla_prepare_image(img, size: int = BITVLA_IMAGE_SIZE,
                         crop_area: float = BITVLA_CROP_AREA):
    """prepare_images_for_vla without TensorFlow: RGB, resized to size x size
    (lanczos), then the centre crop of crop_area of the area (side
    sqrt(crop_area)) resized back to size x size (bilinear, as
    tf.image.crop_and_resize). A Pillow image in, a Pillow image out."""
    from PIL import Image
    img = img.convert("RGB")
    if img.size != (size, size):
        img = img.resize((size, size), Image.Resampling.LANCZOS)
    side = size * math.sqrt(float(crop_area))
    off = (size - side) / 2.0
    return img.resize((size, size), Image.Resampling.BILINEAR,
                      box=(off, off, off + side, off + side))


VELOCITY4_GAINS = {"xy": 1.0, "z": 1.0, "yaw": 1.0}
COGNITIVEDRONE_DIMS = (4, ACTION_DIM)
# the action-vector slots read as (vx, vy, vz, omega), by the statistics' dimension
VELOCITY4_SLOTS = {4: (0, 1, 2, 3), ACTION_DIM: (0, 1, 2, 5)}


def map_velocity4(vx: float, vy: float, vz: float, omega: float, horizon_s: float = 1.0,
                  gains: dict = VELOCITY4_GAINS, extra: dict | None = None) -> dict:
    """The grant's 4-D action (vx, vy, vz, yaw rate), body FLU (x forward, y
    LEFT, z up, omega + counter-clockwise, rad/s), held over the horizon ->
    a LATERAL step {"kind": "velocity4", "fwd_m", "right_m", "down_m",
    "dpsi_rad", "land", "geometry"}: fwd = gx vx T, right = -gx vy T, down =
    -gz vz T, dpsi = -gyaw omega T (+ clockwise). Nothing is dropped; the
    codec's ranges clip it afterwards, recorded (encode_step)."""
    vx, vy, vz, omega = (float(v) for v in (vx, vy, vz, omega))
    t = float(horizon_s)
    fwd_v, left_v = gains["xy"] * vx, gains["xy"] * vy
    climb, rate = gains["z"] * vz, gains["yaw"] * omega
    geo = {"vx": vx, "vy": vy, "vz": vz, "omega": omega, "gains": dict(gains),
           "forward_mps": fwd_v, "left_mps": left_v, "climb_mps": climb,
           "yaw_rate_ccw_rad_s": rate, "horizon_s": t, **(extra or {})}
    return {"kind": "velocity4", "fwd_m": fwd_v * t, "right_m": -left_v * t,
            "down_m": -climb * t, "dpsi_rad": -rate * t, "land": False, "geometry": geo}


class CognitiveDroneFamily(RaceVLAFamily):
    """CognitiveDrone: OpenVLA's prompt and action tokens (RaceVLA's reader,
    with its own dimension), the 4-D velocity reading (rule
    cognitivedrone_velocity4/1). Colour by default: its camera is an RGB
    FPV one, not RaceVLA's monochrome T265."""
    name = "cognitivedrone"

    def __init__(self, stats: dict, unnorm_key: str, *,
                 instruction: str = COGNITIVEDRONE_INSTRUCTION, horizon_s: float = 1.0,
                 gains: dict = VELOCITY4_GAINS, gray: bool = False, **kw):
        super().__init__(stats, unnorm_key, instruction=instruction, horizon_s=horizon_s,
                         gains=gains, gray=gray, **kw)
        self.action_dim = len(stats["q01"])
        if self.action_dim not in VELOCITY4_SLOTS:
            raise ValueError(f"CognitiveDrone statistics of dimension {self.action_dim}: "
                             f"not one of {sorted(VELOCITY4_SLOTS)}")

    def inputs(self, req: dict, intr: dict, history: list[dict]) -> dict:
        return {**super().inputs(req, intr, history), "max_new_tokens": self.action_dim}

    def parse(self, g: dict) -> dict:
        raw = g.get("raw")
        if isinstance(raw, list) and len(raw) != self.action_dim:
            return {"ok": False, "action": None, "tokens": raw, "unnorm_key": self.unnorm_key,
                    "text": " ".join(str(t) for t in raw),
                    "reason": f"not {self.action_dim} integer action tokens: {raw!r}"}
        if not (isinstance(raw, list) and all(type(t) is int for t in raw)):
            return {"ok": False, "action": None, "tokens": None, "unnorm_key": self.unnorm_key,
                    "text": repr(raw),
                    "reason": f"not {self.action_dim} integer action tokens: {raw!r}"}
        lo = self.vocab_size - self.n_bins
        n = tokens_to_normalized(raw, self.vocab_size, self.n_bins)
        return {"ok": True, "reason": None, "tokens": raw, "unnorm_key": self.unnorm_key,
                "text": " ".join(str(t) for t in raw),
                "action": {"action": unnormalize(n, self.stats), "normalized": n},
                "tokens_outside_action_bins": sum(1 for t in raw
                                                  if not lo <= t < self.vocab_size)}

    def map(self, action: dict, intr: dict, pitch_deg: float = 0.0) -> dict:
        a = [float(v) for v in action["action"]]
        slots = VELOCITY4_SLOTS[len(a)]
        unused = {str(i): a[i] for i in range(len(a)) if i not in slots}
        return map_velocity4(*(a[i] for i in slots), horizon_s=self.horizon_s,
                             gains=self.gains, extra={"slots": list(slots), "unused": unused})

    def describe(self) -> dict:
        return {**super().describe(), "action_dim": self.action_dim,
                "slots": list(VELOCITY4_SLOTS[self.action_dim])}


class BitVLAFamily:
    """BitVLA: OpenVLA's prompt, an action chunk out of its own predict_action
    (already un-normalised), row 0 read as the 4-D velocity (rule
    bitvla_chunk_velocity4/1)."""
    name = "bitvla"
    history = False

    def __init__(self, unnorm_key: str, *, instruction: str = BITVLA_INSTRUCTION,
                 horizon_s: float = 1.0, gains: dict = VELOCITY4_GAINS):
        command_text("a car", instruction, allow_fixed=True)
        if not (C._finite_number(horizon_s) and float(horizon_s) > 0):
            raise ValueError(f"horizon_s {horizon_s!r} must be a positive number of seconds")
        self.unnorm_key, self.instruction = unnorm_key, instruction
        self.horizon_s, self.gains = float(horizon_s), dict(gains)

    def prepare(self, img) -> tuple[Any, dict]:
        return img.convert("RGB"), {"gray": False}

    def inputs(self, req: dict, intr: dict, history: list[dict]) -> dict:
        ins = command_text(req["object"], self.instruction, allow_fixed=True)
        return {"prompt": bitvla_user_text(ins, BITVLA_N_IMAGES), "instruction": ins,
                "unnorm_key": self.unnorm_key, "n_images": BITVLA_N_IMAGES}

    def parse(self, g: dict) -> dict:
        raw = g.get("raw")
        out: dict[str, Any] = {"ok": False, "action": None, "reason": None,
                               "unnorm_key": self.unnorm_key,
                               "text": json.dumps(raw, default=repr)}
        if not (isinstance(raw, list) and raw and all(
                isinstance(r, list) and len(r) == ACTION_DIM
                and all(C._finite_number(v) for v in r) for r in raw)):
            out["reason"] = f"not an action chunk of rows of {ACTION_DIM} finite numbers"
            return out
        out.update({"ok": True, "action": {"chunk": [[float(v) for v in r] for r in raw]},
                    "chunk_len": len(raw)})
        return out

    def map(self, action: dict, intr: dict, pitch_deg: float = 0.0) -> dict:
        a = action["chunk"][0]
        return map_velocity4(a[0], a[1], a[2], a[5], horizon_s=self.horizon_s, gains=self.gains,
                             extra={"row": 0, "unused": {"3": a[3], "4": a[4], "6": a[6]},
                                    "rows_not_flown": len(action["chunk"]) - 1})

    def mapping_params(self) -> dict:
        return {"horizon_s": self.horizon_s, "gains": dict(self.gains)}

    def describe(self) -> dict:
        return {"instruction": self.instruction, "prompt": BITVLA_USER_TEXT,
                "n_images": BITVLA_N_IMAGES, "unnorm_key": self.unnorm_key,
                "horizon_s": self.horizon_s, "gains": dict(self.gains), "row_flown": 0}


# --------------------------------------------------------------------------- #
# The models (heavy imports inside)
# --------------------------------------------------------------------------- #
class ScriptedForeignModel:
    """A stand-in that answers scripted NATIVE outputs in turn (a DroneCATS
    text, a RaceVLA token list), for client development and tests. Its
    calls are kept: the image, the inputs, the history and the prompt
    text (the inputs as canonical JSON)."""
    precision, attn, merged = "fake", "none", False

    def __init__(self, outputs: list, delay_s: float = 0.0):
        if not outputs:
            raise ValueError("ScriptedForeignModel needs at least one scripted output")
        self.outputs, self.delay_s = list(outputs), float(delay_s)
        self.calls: list[dict] = []

    def generate(self, image, inputs: dict) -> dict:
        t0 = time.perf_counter()
        if self.delay_s:
            time.sleep(self.delay_s)
        raw = self.outputs[len(self.calls) % len(self.outputs)]
        text = json.dumps(inputs, sort_keys=True, ensure_ascii=False, default=repr)
        self.calls.append({"image": image, "inputs": inputs, "history": inputs.get("history"),
                           "prompt_text": text})
        dt = time.perf_counter() - t0
        return {"raw": copy.deepcopy(raw), "prompt_text": text, "pre_s": 0.0, "gen_s": dt,
                "model_s": dt, "new_tokens": None, "prompt_tokens": None}


# DroneCATS nf4: the modules kept in bf16 (the vision encoder, its projector, the
# output head); the language layers are quantised.
DRONECATS_NF4_SKIP = ("visual", "projector", "lm_head")
DRONECATS_INT4_GROUP = 128
# torchao >= 0.15 (transformers 5.20's minimum): its default int4 packing needs
# fbgemm-gpu-genai, which has no Jetson build; tile_packed_to_4d is torch's own
# tinygemm kernel (checked on the Orin Nano, torch 2.8 / torchao 0.15)
DRONECATS_INT4_PACKING = "tile_packed_to_4d"
# the package each quantised precision needs, checked before a model loads
PRECISION_PACKAGE = {"nf4": "bitsandbytes", "int4": "torchao"}


def package_available(name: str) -> bool:
    """`name` is importable here (checked before a model is loaded)."""
    import importlib.util
    return importlib.util.find_spec(name) is not None


def bitsandbytes_available() -> bool:
    return package_available("bitsandbytes")


def _sync(torch, device: str) -> None:
    if str(device).startswith("cuda"):
        torch.cuda.synchronize()


class DroneCATSModel:
    """Cosmos3EdgeForConditionalGeneration + its processor (the card's
    loading code; transformers>=5.18, the dronecats env). bf16 is the card's
    precision. nf4 (bitsandbytes 4-bit, compute bf16) and int4 (torchao
    int4 weight-only, group 128: the kernel is in torch itself, so it runs on
    the Orin, where the PyPI bitsandbytes wheel has no sm_87 kernels) quantise
    the language layers only - the vision encoder, the projector and lm_head
    stay bf16 (DRONECATS_NF4_SKIP) - so the 2B model fits beside the detector
    on an 8 GB Jetson."""

    def __init__(self, weights_dir: str | Path, *, attn: str, device: str = "cuda:0",
                 precision: str = "bf16"):
        import torch
        from transformers import AutoProcessor, Cosmos3EdgeForConditionalGeneration
        self.torch, self.device = torch, device
        t0 = time.perf_counter()
        self.processor = AutoProcessor.from_pretrained(str(weights_dir))
        kw: dict[str, Any] = dict(dtype=torch.bfloat16, device_map={"": device},
                                  attn_implementation=attn)
        if precision == "nf4":
            from transformers import BitsAndBytesConfig
            kw["quantization_config"] = BitsAndBytesConfig(
                load_in_4bit=True, bnb_4bit_compute_dtype=torch.bfloat16,
                bnb_4bit_quant_type="nf4", llm_int8_skip_modules=list(DRONECATS_NF4_SKIP))
        elif precision == "int4":
            from torchao.quantization import Int4WeightOnlyConfig
            from transformers import TorchAoConfig
            kw["quantization_config"] = TorchAoConfig(
                Int4WeightOnlyConfig(group_size=DRONECATS_INT4_GROUP,
                                     int4_packing_format=DRONECATS_INT4_PACKING),
                modules_to_not_convert=list(DRONECATS_NF4_SKIP))
        self.model = Cosmos3EdgeForConditionalGeneration.from_pretrained(
            str(weights_dir), **kw).eval()
        self.timing = {"load_total_s": time.perf_counter() - t0}

    def generate(self, image, inputs: dict) -> dict:
        torch = self.torch
        t0 = time.perf_counter()
        msgs = copy.deepcopy(inputs["messages"])
        msgs[1]["content"][1]["image"] = image
        text = self.processor.apply_chat_template(msgs, add_generation_prompt=True,
                                                  tokenize=False, enable_thinking=False,
                                                  skip_reasoning=True)
        if "<|camera_aux|>" in text:
            raise ValueError("the chat template left its <|camera_aux|> placeholder: the model "
                             "would get an input it was never trained on (the card)")
        enc = self.processor(text=[text], images=[image], return_tensors="pt").to(
            self.model.device)
        n_prompt = int(enc["input_ids"].shape[1])
        t1 = time.perf_counter()
        with torch.inference_mode():
            out = self.model.generate(**enc, max_new_tokens=int(inputs["max_new_tokens"]),
                                      do_sample=False)
        _sync(torch, self.device)
        t2 = time.perf_counter()
        gen = out[0, n_prompt:]
        raw = self.processor.decode(gen, skip_special_tokens=True)
        t3 = time.perf_counter()
        return {"raw": raw, "prompt_text": text, "new_tokens": int(gen.shape[0]),
                "prompt_tokens": n_prompt, "pre_s": t1 - t0, "gen_s": t2 - t1, "model_s": t3 - t0}


class RaceVLAModel:
    """RaceVLA's merged OpenVLA-7B (trust_remote_code, the vla-real env's
    transformers 4.40.1). generate() is predict_action up to the tokens
    (module docstring, RACEVLA INPUT)."""

    def __init__(self, weights_dir: str | Path, *, precision: str, attn: str,
                 device: str = "cuda:0"):
        import torch
        from transformers import AutoModelForVision2Seq, AutoProcessor
        self.torch, self.device = torch, device
        t0 = time.perf_counter()
        self.processor = AutoProcessor.from_pretrained(str(weights_dir), trust_remote_code=True)
        kw: dict[str, Any] = dict(attn_implementation=attn, torch_dtype=torch.bfloat16,
                                  low_cpu_mem_usage=True, trust_remote_code=True,
                                  device_map={"": device})
        if precision == "nf4":
            from transformers import BitsAndBytesConfig
            kw["quantization_config"] = BitsAndBytesConfig(
                load_in_4bit=True, bnb_4bit_compute_dtype=torch.bfloat16,
                bnb_4bit_quant_type="nf4")
        self.model = AutoModelForVision2Seq.from_pretrained(str(weights_dir), **kw).eval()
        self.vocab_size = int(getattr(self.model, "vocab_size", OPENVLA_VOCAB_SIZE))
        self.n_bins = int(len(getattr(self.model, "bin_centers", [0] * (OPENVLA_N_BINS - 1)))) + 1
        self.norm_stats = getattr(self.model, "norm_stats", None)
        self.timing = {"load_total_s": time.perf_counter() - t0}

    def generate(self, image, inputs: dict) -> dict:
        torch = self.torch
        t0 = time.perf_counter()
        enc = self.processor(inputs["prompt"], image, return_tensors="pt")     # server.py:33
        ids = enc["input_ids"]
        if int(ids[0, -1]) != OPENVLA_EMPTY_TOKEN:
            ids = torch.cat((ids, torch.tensor([[OPENVLA_EMPTY_TOKEN]], dtype=ids.dtype)), dim=1)
        pv = enc["pixel_values"].to(self.device, dtype=torch.bfloat16)
        # RaceVLA's 7; CognitiveDrone's family asks for its own dimension
        n = int(inputs.get("max_new_tokens", ACTION_DIM))
        t1 = time.perf_counter()
        with torch.inference_mode():
            out = self.model.generate(ids.to(self.device), pixel_values=pv,
                                      max_new_tokens=n, do_sample=False)
        _sync(torch, self.device)
        t2 = time.perf_counter()
        toks = [int(t) for t in out[0, -n:].tolist()]
        return {"raw": toks, "prompt_text": inputs["prompt"], "new_tokens": n,
                "prompt_tokens": int(ids.shape[1]), "pre_s": t1 - t0, "gen_s": t2 - t1,
                "model_s": time.perf_counter() - t0}


def import_bitvla(code_dir: str | Path) -> dict:
    """BitVLA's model class and openvla-oft's L1 action head, from BitVLA's
    repository folder `code_dir` (github.com/ustcwhy/BitVLA openvla-oft/): what
    its README's `pip install -e openvla-oft` and `-e openvla-oft/bitvla` put
    on the path (the folder, for `bitvla` and `prismatic`; its bitvla/ folder,
    for the bare `configuration_bit_vla` import of the model file). prismatic's
    package __init__ files import its training stack (TensorFlow, RLDS,
    draccus, rich), which inference never runs and which has no aarch64
    Python 3.12 build here, so the packages the loader reads are registered by
    path without running their __init__ (as _import_codec does for guardrail)."""
    import types
    d = Path(code_dir).expanduser()
    if not (d / "bitvla" / "model" / "bitvla_for_action_prediction.py").is_file() or \
            not (d / "prismatic" / "models" / "action_heads.py").is_file():
        raise ImportError(f"{d}: not BitVLA's openvla-oft folder (no bitvla/model/"
                          f"bitvla_for_action_prediction.py or prismatic/models/action_heads.py)")
    for p in (d / "bitvla", d):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    for name in ("prismatic", "prismatic.vla", "prismatic.training", "prismatic.models",
                 "bitvla"):
        if name not in sys.modules:
            m = types.ModuleType(name)
            m.__path__ = [str(d.joinpath(*name.split(".")))]
            m.__doc__ = f"{name}, registered by path by demo/vla_server_foreign.import_bitvla"
            sys.modules[name] = m
    from prismatic.vla import constants as pc
    from prismatic.models.action_heads import L1RegressionActionHead
    from bitvla.model.bitvla_for_action_prediction import BitVLAForActionPrediction
    if (pc.ACTION_DIM, pc.NUM_ACTIONS_CHUNK) != (ACTION_DIM, 8):
        raise ImportError(f"prismatic picked ACTION_DIM {pc.ACTION_DIM}, NUM_ACTIONS_CHUNK "
                          f"{pc.NUM_ACTIONS_CHUNK}: not the LIBERO constants (7, 8)")
    code = d / "bitvla" / "model" / "bitvla_for_action_prediction.py"
    return {"model_class": BitVLAForActionPrediction, "head_class": L1RegressionActionHead,
            "num_actions_chunk": int(pc.NUM_ACTIONS_CHUNK), "action_dim": int(pc.ACTION_DIM),
            "code": {"dir": str(d), "model_file": "bitvla/model/bitvla_for_action_prediction.py",
                     "model_file_sha256": hashlib.sha256(code.read_bytes()).hexdigest()}}


class BitVLAModel:
    """BitVLA's checkpoint loaded as its LIBERO evaluator loads it
    (openvla-oft/experiments/robot/bitnet_utils.get_bitnet_vla and
    run_libero_eval_bitnet.initialize_model), in an environment with its
    transformers fork (4.51.0.dev0: the BitNet text model and the ternary
    SigLIP in models/llava). First run on the AGX Orin on 2026-11-22
    (docs/data/bitvla_loader_20261122); the version written on 2026-11-17
    before any download could not have run (no set_constant, norm_stats None,
    OpenVLA's prompt with no image token, 4-D pixel values).
      The model class is the one in BitVLA's repository, not the checkpoint's
    bitvla_for_action_prediction.py: the evaluator overwrites the checkpoint's
    copy with the repository's (check_model_logic_mismatch), and they differ -
    the repository's passes use_bi_attn=True (OFT's bidirectional attention
    for parallel decoding, as trained), the checkpoint's runs causal attention.
    Its sha256 is in `code`. dataset_statistics.json goes into norm_stats (the
    config's is null); set_constant gets bitvla/constants.py's token ids.
      Input: two copies of the frame (the checkpoint's two cameras, the drone's
    one; BITVLA_N_IMAGES), each through bitvla_prepare_image and the
    checkpoint's SigLIP processor, as pixel values (1, n_images, 3, 224, 224);
    the chat-templated prompt with each image token expanded to one per
    patch. No proprio: a drone has no gripper state (the LIBERO fine-tunes
    were trained with one, one more reason their output is a conformance
    shell, module docstring). Output: the un-normalised chunk,
    NUM_ACTIONS_CHUNK rows of 7."""

    def __init__(self, weights_dir: str | Path, *, device: str = "cuda:0",
                 code_dir: str | Path | None = None):
        import os
        import torch
        from transformers import AutoProcessor
        code_dir = code_dir or os.environ.get("BITVLA_OFT_DIR")
        if not code_dir:
            raise ImportError("BitVLA needs its repository's openvla-oft folder (--bitvla-code "
                              "DIR or BITVLA_OFT_DIR; github.com/ustcwhy/BitVLA)")
        b = import_bitvla(code_dir)
        self.torch, self.device = torch, device
        self.chunk_rows = b["num_actions_chunk"]
        t0 = time.perf_counter()
        d = Path(weights_dir)
        self.processor = AutoProcessor.from_pretrained(str(d), trust_remote_code=True)
        t1 = time.perf_counter()
        self.model = b["model_class"].from_pretrained(
            str(d), torch_dtype=torch.bfloat16, low_cpu_mem_usage=True).eval().to(device)
        self.model.norm_stats = json.loads((d / "dataset_statistics.json").read_text(
            encoding="utf-8"))
        self.model.set_constant(**BITVLA_TOKEN_IDS)
        t2 = time.perf_counter()
        hidden = int(self.model.config.text_config.hidden_size)
        head_pt = sorted(d.glob("action_head--*.pt"))[-1]
        self.head = b["head_class"](input_dim=hidden, hidden_dim=hidden, action_dim=ACTION_DIM)
        sd = torch.load(str(head_pt), map_location="cpu", weights_only=True)
        self.head.load_state_dict({k.removeprefix("module."): v for k, v in sd.items()})
        self.head = self.head.to(device, dtype=torch.bfloat16).eval()
        _sync(torch, device)
        self.checkpoint, self.code = head_pt.name, b["code"]
        ip = self.processor.image_processor
        self.per_image = (BITVLA_IMAGE_SIZE // int(self.processor.patch_size)) ** 2 + int(
            getattr(self.processor, "num_additional_image_tokens", 0) or 0)
        self.image_pipeline = {"n_images": BITVLA_N_IMAGES, "size": BITVLA_IMAGE_SIZE,
                               "crop_area": BITVLA_CROP_AREA, "tokens_per_image": self.per_image,
                               "processor": type(ip).__name__, "proprio": None}
        self.timing = {"processor_s": t1 - t0, "model_s": t2 - t1,
                       "head_s": time.perf_counter() - t2, "load_total_s": time.perf_counter() - t0}

    def encode(self, image, inputs: dict) -> dict:
        """The evaluator's input for one frame: input_ids, attention_mask and
        pixel values (1, n_images, 3, 224, 224) on the device, and the text."""
        torch = self.torch
        n = int(inputs.get("n_images", BITVLA_N_IMAGES))
        frame = bitvla_prepare_image(image)
        pv = [self.processor.image_processor.preprocess(frame, return_tensors="pt")
              ["pixel_values"][0] for _ in range(n)]
        text = self.processor.tokenizer.apply_chat_template(
            [{"role": "user", "content": inputs["prompt"]}], tokenize=False,
            add_generation_prompt=True)
        text = bitvla_expand_images(text, self.per_image, n)
        ids = torch.tensor(self.processor.tokenizer(text, add_special_tokens=True).input_ids)
        ids = ids.unsqueeze(0)
        return {"input_ids": ids.to(self.device, dtype=torch.long),
                "attention_mask": torch.ones(ids.shape, dtype=torch.long).to(self.device),
                "pixel_values": torch.stack(pv, dim=0).unsqueeze(0).to(
                    self.device, dtype=torch.bfloat16), "text": text}

    def generate(self, image, inputs: dict) -> dict:
        torch = self.torch
        t0 = time.perf_counter()
        enc = self.encode(image, inputs)
        text = enc.pop("text")
        t1 = time.perf_counter()
        with torch.inference_mode():
            actions, _ = self.model.predict_action(**enc, unnorm_key=inputs["unnorm_key"],
                                                   action_head=self.head, proprio=None,
                                                   proprio_projector=None)
        _sync(torch, self.device)
        t2 = time.perf_counter()
        return {"raw": [[float(v) for v in row] for row in actions.tolist()],
                "prompt_text": text.replace(BITVLA_IMAGE_TOKEN * self.per_image,
                                            f"{BITVLA_IMAGE_TOKEN}x{self.per_image}"),
                "new_tokens": None, "prompt_tokens": int(enc["input_ids"].shape[1]),
                "pre_s": t1 - t0, "gen_s": t2 - t1, "model_s": time.perf_counter() - t0}


AIOTVLA_CSP_PLACEMENT = ("in front of the object words, one space between: AIoT-VLA's "
                         "grounding query and its text-embedding token read "
                         "'<csp text> <object words>' (demo/vla_server_foreign.py "
                         "AIOTVLAFamily, THE CSP SLOT)")


def aiotvla_csp_slot(tokenizer, model_id: str, window: int) -> dict:
    """The csp_slot block of an AIoT-VLA hello: the placement, the text
    window (OWL-ViT's text max_position_embeddings) and the special tokens
    the tokenizer adds to every query (counted on the empty text), and the
    tokenizer's id, so a client counts with the same one."""
    specials = len(tokenizer("", add_special_tokens=True)["input_ids"])
    return {"placement": AIOTVLA_CSP_PLACEMENT, "text_window_tokens": int(window),
            "special_tokens": int(specials), "tokenizer": str(model_id),
            "truncation": "never: a query over the window is refused"}


def check_text_window(tokenizer, text: str, window: int) -> int:
    """The query's tokens with its special tokens; C.CodecError(ERR_BAD_CSP)
    when they exceed `window` (aiotvla_csp_slot, AIOTVLAModel.check_inputs)."""
    n = len(tokenizer(text, add_special_tokens=True)["input_ids"])
    if n > int(window):
        raise C.CodecError(C.ERR_BAD_CSP, f"the query is {n} tokens with its special tokens, "
                                          f"over the backbone's {int(window)}-token text "
                                          f"window; refused, never truncated (a cut would drop "
                                          f"the object words at its end)")
    return n


class AIOTVLAModel:
    """training/aiotvla: the frozen OWL-ViT backbone and the trained head of
    <weights>/head.pt. generate() grounds the object words in the frame,
    pushes the maps into its history ring (core.Ring: one flight at a time,
    reset on a gap or a time that runs backwards) and answers the head's
    decoded step. The checkpoint's core constants must be this checkout's
    (history offsets, grids, PCA size): refused otherwise.

    v7 (core LATERAL, MEMORY): the axes are the checkpoint's (a lateral one
    answers right_m too); a checkpoint with a memory token grounds the
    object words AND their core.CONTRAST phrases, and runs core.TargetMemory
    over the requests (its box, logit and contrast), reset with the ring.
    Its memory constants must be this checkout's."""
    precision, attn, merged = "fp16", "sdpa", False

    def __init__(self, weights_dir: str | Path, *, device: str = "cuda:0"):
        import numpy as np
        import torch
        from training.aiotvla import core as NC
        from training.aiotvla.backbone import OwlBackbone
        from training.aiotvla.model import HeadConfig, AIOTVLAHead
        self.np, self.torch, self.NC, self.device = np, torch, NC, device
        t0 = time.perf_counter()
        ck = torch.load(Path(weights_dir) / "head.pt", map_location=device, weights_only=False)
        self.axes = tuple(ck["core"].get("AXES", NC.AXES))
        mine = {"PCA_DIM": NC.PCA_DIM, "LABEL_HORIZON_S": NC.LABEL_HORIZON_S,
                "GRIDS": {a: [float(NC.GRIDS[a][0]), float(NC.GRIDS[a][-1]), len(NC.GRIDS[a])]
                          for a in self.axes}}
        theirs = {k: ck["core"][k] for k in mine}
        if json.dumps(mine, sort_keys=True) != json.dumps(
                {k: (list(v) if isinstance(v, tuple) else v) for k, v in theirs.items()},
                sort_keys=True, default=list):
            raise SystemExit(f"{weights_dir}/head.pt was trained with other core constants "
                             f"({theirs}) than this checkout's ({mine})")
        self.horizon_s = float(ck["core"]["LABEL_HORIZON_S"])
        # the camera it was trained on (training/aiotvla/train.py; a checkpoint
        # from before 30 Oct was trained on VLAFront)
        self.front_source = ck.get("front_source", "vla")
        offsets = tuple(float(o) for o in ck["core"]["HIST_OFFSETS_S"])
        tol = float(ck["core"].get("HIST_TOL_S", NC.HIST_TOL_S))
        self.bb = OwlBackbone(ck.get("backbone") or "google/owlvit-base-patch32", device=device)
        self.bb.set_pca(ck["pca_mean"], ck["pca_comps"])
        self.head = AIOTVLAHead(HeadConfig(**ck["config"])).to(device).eval()
        self.head.load_state_dict(ck["state_dict"])
        self.with_box = int(ck["config"].get("n_stats", 4)) == 8
        self.ring = NC.Ring(offsets=offsets, tol=tol, with_box=self.with_box)
        self.memory = None
        self.contrast = {}
        if int(ck["config"].get("n_mem", 0)) > 0:
            theirs_m = dict(ck["core"].get("MEMORY") or {})
            # the contrast phrases are the checkpoint's own (core.CONTRAST may
            # have grown since); every other memory constant must be this
            # checkout's
            self.contrast = {k: tuple(v) for k, v in theirs_m.pop("contrast", {}).items()}
            mine_m = {k: v for k, v in NC.memory_constants().items() if k != "contrast"}
            if json.dumps(theirs_m, sort_keys=True) != json.dumps(mine_m, sort_keys=True):
                raise SystemExit(f"{weights_dir}/head.pt was trained with other memory "
                                 f"constants ({theirs_m}) than this checkout's ({mine_m})")
            if self.front_source not in NC.CAMERAS or not ck.get("front_wh"):
                raise SystemExit(f"{weights_dir}/head.pt: the memory needs a known camera, "
                                 f"not {self.front_source!r}")
            hfov, pitch = NC.CAMERAS[self.front_source]
            w, h = ck["front_wh"]
            self.memory = NC.TargetMemory(h / w, hfov, pitch)
        self.n_text = int(ck["config"].get("n_text", 0))
        if self.n_text > 0 and (ck["core"].get("TEXT") or {}).get("backbone") != self.bb.model_id:
            raise SystemExit(f"{weights_dir}/head.pt: its text embeddings are not this "
                             f"backbone's ({self.bb.model_id})")
        self.checkpoint = {"epoch": ck.get("epoch"), "holdout": ck.get("holdout"),
                           "data": {k: ck["data"][k] for k in ("samples_sha256", "n_train",
                                                              "n_holdout")},
                           "pca_sha256": ck.get("pca_sha256"), "backbone": ck.get("backbone")}
        self.timing = {"load_total_s": time.perf_counter() - t0}

    def csp_slot(self) -> dict:
        """The hello's `foreign.config.csp_slot` (AIOTVLAFamily, THE CSP
        SLOT): where a CSP arm's text goes and the backbone's text window,
        which guardrail/vla_prefix.slot_for budgets the CSP against."""
        return aiotvla_csp_slot(self.bb.proc.tokenizer, self.bb.model_id,
                                self.bb.model.config.text_config.max_position_embeddings)

    def check_inputs(self, inputs: dict) -> None:
        """Refuse (CodecError ERR_BAD_CSP) a query over the text window: the
        CLIP text encoder has no position beyond it, and a truncated query
        loses its end, the object words. Called before generate()."""
        check_text_window(self.bb.proc.tokenizer, inputs["instruction"],
                          self.bb.model.config.text_config.max_position_embeddings)

    def generate(self, image, inputs: dict) -> dict:
        np, torch, NC = self.np, self.torch, self.NC
        t0 = time.perf_counter()
        phrase = inputs["instruction"]
        # The contrast phrases are the object words' (a CSP arm's query is
        # "<csp> <object words>"; AIOTVLAFamily, THE CSP SLOT).
        neg = (self.contrast.get(inputs.get("object", phrase), ())
               if self.memory is not None else ())
        out = self.bb.maps([np.asarray(image)], [phrase, *neg],
                           with_boxes=self.with_box or self.memory is not None)
        g, a = out[0], out[1]
        box = out[2][0, 0] if (self.with_box or self.memory is not None) else None
        _sync(torch, self.device)
        t1 = time.perf_counter()
        pose = inputs["pose"]
        why = self.ring.push(inputs["t_capture"], pose, g[0, 0], a[0],
                             box if self.with_box else None)
        s = self.ring.slots()
        dev = self.device
        x = [torch.from_numpy(s[k]).unsqueeze(0).to(dev) for k in ("g", "a", "stats", "proprio")]
        valid = torch.from_numpy(s["valid"]).unsqueeze(0).to(dev)
        mem_out = None
        extra = []
        if self.memory is not None:
            if why:
                self.memory.reset()
            con = NC.grounding_contrast(g[0], 0, tuple(range(1, 1 + len(neg))))
            mem_out = self.memory.step(float(inputs["t_capture"]),
                                       (pose["x"], pose["y"], pose["up"], pose["yaw_rad"]),
                                       box, float(np.max(g[0, 0])), con)
            extra = [torch.from_numpy(mem_out).unsqueeze(0).to(dev)]
        if self.n_text > 0:
            e = self.bb.text_embeds([phrase]).float()
            extra = (extra or [None]) + [e / e.norm(dim=1, keepdim=True)]
        with torch.inference_mode():
            logits, aux = self.head(*x, valid, *extra)
        probs = {ax: torch.softmax(logits[ax][0].float(), 0).cpu().numpy() for ax in self.axes}
        aux = aux[0].float().cpu().numpy()
        _sync(torch, self.device)
        t2 = time.perf_counter()
        raw = {ax: NC.decode(probs[ax], ax) for ax in self.axes}
        raw.update({"visible_p": float(1.0 / (1.0 + math.exp(-float(aux[0])))),
                    "bearing_rad": float(aux[1]) * 0.8, "slots_valid": s["n_valid"],
                    "history_reset": why,
                    "peak_p": {ax: round(float(probs[ax].max()), 4) for ax in self.axes}})
        if mem_out is not None:
            m = dict(zip(NC.MEM_FIELDS, (float(v) for v in mem_out)))
            raw["memory"] = {"valid": m["valid"] > 0.5, "accepted": m["accepted"] > 0.5,
                             "range_m": round(m["range"] * 30.0, 2),
                             "bearing_rad": round(m["bearing"], 4),
                             "age_s": round(m["age"] * NC.MEM_MAX_AGE_S, 2),
                             "meas": m["meas"] > 0.5, "contrast": round(m["contrast"], 3)}
        return {"raw": raw, "pre_s": t1 - t0, "gen_s": t2 - t1,
                "model_s": time.perf_counter() - t0, "new_tokens": None, "prompt_tokens": None}


# --------------------------------------------------------------------------- #
# Identity
# --------------------------------------------------------------------------- #
def weight_files(family: str, weights_dir: str | Path) -> list[Path]:
    """What weights_sha256 covers: the shards model.safetensors.index.json
    names (vla_server_v2.base_weight_files), and for RaceVLA its
    dataset_statistics.json, which changes every action. For BitVLA also its
    config.json and the action head (the model code that runs is pinned by
    BitVLAModel.code, in the identity's facts)."""
    if family == "aiotvla":
        return [Path(weights_dir) / "head.pt"]
    files = S.base_weight_files(weights_dir)
    if family in ("racevla", "cognitivedrone", "bitvla"):
        files.append(Path(weights_dir) / "dataset_statistics.json")
    if family == "bitvla":
        files.extend(sorted(Path(weights_dir).glob("action_head--*.pt")))
        files.extend(Path(weights_dir) / n for n in BITVLA_CODE_FILES)
    return files


def foreign_identity(family: str, *, name: str, folder: str, revision: str | None,
                     digest: str | None, precision: str, attn: str, front_source: str,
                     facts: dict | None = None) -> dict:
    """The `model` object every answer carries (module docstring, IDENTITY):
    the brief's six fields under the model's own id, `variant` "foreign" and
    the `foreign` block aerialvla_codec.foreign_block validates."""
    if family not in FAMILIES:
        raise ValueError(f"{family!r} is not one of the allow-listed {list(FAMILIES)}")
    if front_source not in C.FRONT_SOURCES:
        raise ValueError(f"front source {front_source!r} is not one of {list(C.FRONT_SOURCES)}")
    sha8 = digest[:8] if isinstance(digest, str) and digest else "unhashed"
    ident = {"id": f"{family}/{name}@{sha8}", "base": f"{folder}@{(revision or 'unknown')[:8]}",
             "weights_sha256": digest, "precision": precision, "attn": attn, "merged": False,
             "agreement": None, "variant": C.FOREIGN_VARIANT,
             "foreign": {"family": family, "model": name, "upstream": dict(UPSTREAM[family]),
                         "bottom_tile": C.FOREIGN_TILE_NONE, "speed_words": None,
                         "front_source": front_source,
                         "camera": dict(C.FRONT_SOURCES[front_source]),
                         "native_output": NATIVE_OUTPUT[family],
                         "mapping": MAPPING_RULES[family], "config": dict(facts or {})}}
    C.foreign_block(ident)                          # this server's own claim, checked
    return ident


def stand_in_identity(family: str) -> dict:
    """The scripted stand-in's: a fake: id, no digest - never a VLA."""
    return {"id": f"fake:{family}-scripted", "base": "none", "weights_sha256": None,
            "precision": "fake", "attn": "none", "merged": False, "agreement": None,
            "variant": "stand-in", "foreign": None}


# --------------------------------------------------------------------------- #
# The protocol core
# --------------------------------------------------------------------------- #
class ForeignServer(S.V2Server):
    """vla_server_v2.V2Server with a foreign model (module docstring): its
    transport, validation, log, counts and health, and an infer that builds
    the model's own input, runs it, reads its native output and maps it to
    the step text. `family` is a DroneCATSFamily / RaceVLAFamily; `model`
    has generate(image, inputs) -> {"raw", "model_s", ...}; decode_front,
    prepare and hash_fn are parameters so the protocol is tested without
    Pillow. The camera is the identity's front source (or `front_source`
    for a stand-in, whose identity declares none)."""

    def __init__(self, family, model, identity: dict, log_path=None, *,
                 hello_extra: dict | None = None, decode_front: Callable | None = None,
                 hash_fn: Callable | None = None, prepare: Callable | None = None,
                 front_source: str | None = None, history_gap_s: float = HISTORY_GAP_S,
                 session_key: Callable[[], Any] = threading.get_ident,
                 clock: Callable[[], float] = time.perf_counter):
        super().__init__(model, identity, log_path, hello_extra=hello_extra,
                         hash_fn=hash_fn or image_sha256, clock=clock)
        self.family = family
        self.decode_front = decode_front or _decode_front
        self.prepare = prepare or family.prepare
        blk = C.foreign_block(identity)
        src = front_source or (blk["front_source"] if blk is not None else C.DEFAULT_FRONT_SOURCE)
        if src not in C.FRONT_SOURCES:
            raise ValueError(f"front source {src!r} is not one of {list(C.FRONT_SOURCES)}")
        self.front_source, self.camera = src, dict(C.FRONT_SOURCES[src])
        if not (C._finite_number(history_gap_s) and float(history_gap_s) > 0):
            raise ValueError("history_gap_s must be a positive number of seconds")
        self.history_gap_s = float(history_gap_s)
        self.session_key = session_key
        self._sessions: dict[Any, dict] = {}
        self._sess_lock = threading.Lock()

    # -- the per-connection history ------------------------------------------ #
    def _session(self, key) -> dict:
        s = self._sessions.get(key)
        if s is None:
            if len(self._sessions) >= MAX_SESSIONS:
                self._sessions.pop(next(iter(self._sessions)))
            s = self._sessions[key] = {"entries": [], "t_last": None}
        return s

    def _history(self, key, t: float) -> tuple[list[dict], str | None]:
        """The session's actions before this capture, and why they were just
        reset (a gap, time running backwards), or None."""
        with self._sess_lock:
            s = self._session(key)
            why = None
            if s["t_last"] is not None:
                if t < s["t_last"]:
                    why = "t_capture went backwards"
                elif t - s["t_last"] > self.history_gap_s:
                    why = (f"a gap of {t - s['t_last']:.1f} s between captures (more than "
                           f"{self.history_gap_s:g} s)")
            if why is not None:
                s["entries"] = []
            s["t_last"] = t
            return [dict(e) for e in s["entries"]], why

    def _remember(self, key, action: dict, t: float) -> None:
        with self._sess_lock:
            s = self._session(key)
            s["entries"] = (s["entries"] + [{"action": action, "t": float(t)}])[-MAX_HISTORY:]

    # -- responses ------------------------------------------------------------ #
    def _infer_error(self, req: Any, error: str) -> dict:
        return {**super()._infer_error(req, error), "native": None, "mapping": None,
                "timing": None}

    def handle(self, req: Any) -> tuple[dict, bool, dict]:
        resp, stop, extra = super().handle(req)
        if isinstance(req, dict) and req.get("op") == "hello" and resp.get("ok"):
            # every RemoteVLA connection says hello first: a new episode
            with self._sess_lock:
                self._sessions.pop(self.session_key(), None)
        return resp, stop, extra

    @staticmethod
    def _check_result(g: Any) -> float:
        if not isinstance(g, dict):
            raise TypeError(f"generate() returned {type(g).__name__}, not a dict")
        if not C._finite_number(g.get("model_s")):
            raise ValueError(f"generate() returned no finite model_s ({g.get('model_s')!r})")
        return float(g["model_s"])

    def infer(self, req: dict) -> tuple[dict, bool, dict]:
        self._count("infer")
        t0 = self.clock()
        key = self.session_key()
        try:
            if req["csp_mode"] != "off" and not getattr(self.family, "csp_slot", False):
                raise C.CodecError(C.ERR_BAD_CSP, f"csp_mode {req['csp_mode']!r}: the "
                                                  f"{self.family.name} prompt has no CSP slot")
            img = self.decode_front(req)
            src_size = list(img.size)
            mimg, pinfo = self.prepare(img)
            intr = intrinsics(*mimg.size, self.camera["hfov_deg"])
            hist, reset = self._history(key, float(req["t_capture"]))
            inputs = self.family.inputs(req, intr, hist)
            if hasattr(self.model, "check_inputs"):
                # AIoT-VLA's text window (AIOTVLAModel.check_inputs): an
                # over-long query is a refusal, as any other bad input
                self.model.check_inputs(inputs)
            image_sha = self.hash_fn(mimg)
        except C.CodecError as exc:
            self._count("refused")
            return self._infer_error(req, f"{exc.code}: {exc.detail}"), False, {}
        try:
            with self._model_lock:
                self._in_flight_since = time.time()
                try:
                    g = self.model.generate(mimg, inputs)
                finally:
                    self._in_flight_since = None
            model_s = self._check_result(g)
        except Exception as exc:                                  # noqa: BLE001
            self._t_last_inference_error = time.time()
            self._count("inference_error")
            return (self._infer_error(req, f"{C.ERR_INFERENCE}: {type(exc).__name__}: {exc}"),
                    False, {"inputs": json.loads(json.dumps(inputs, default=repr))})
        self._t_last_ok_infer = time.time()
        nat = self.family.parse(g)
        mapping, raw_text, bins, step, land = None, "", None, None, False
        if nat["ok"]:
            m = self.family.map(nat["action"], intr, pitch_deg=self.camera["pitch_deg"])
            lateral = m.get("right_m") is not None
            st = encode_step(m["fwd_m"], m["down_m"], m["dpsi_rad"], land=m["land"],
                             right_m=m.get("right_m"))
            # the AeroVLA server's own reading of the text this server answers
            p = C.parse_action(st["text"], require_eos=True, lateral=lateral)
            if not p.parse_ok:                                     # pragma: no cover
                raise AssertionError(f"the step text {st['text']!r} fails the reader: {p.reason}")
            raw_text, bins, step, land = st["text"], list(p.bins), p.step.to_dict(), p.land
            mapping = {"rule": MAPPING_RULES[self.family.name], "kind": m["kind"],
                       "requested": st["requested"], "clipped": st["clipped"], "bins": bins,
                       "flown": step, "land": land, "quantize": QUANTIZE_RULE,
                       "geometry": m["geometry"], "camera": dict(self.camera),
                       **self.family.mapping_params()}
            if self.family.history:
                self._remember(key, nat["action"], float(req["t_capture"]))
        else:
            self._count("parse_fail")
        self._count("land", 1 if land else 0)
        prompt_text = g.get("prompt_text")
        if not isinstance(prompt_text, str):
            prompt_text = json.dumps(inputs, sort_keys=True, ensure_ascii=False, default=repr)
        native = {"family": self.family.name, **{k: v for k, v in nat.items()},
                  "command": inputs.get("command", inputs.get("instruction")),
                  "history": inputs.get("history"), "history_reset": reset,
                  "camera_aux": inputs.get("camera_aux"),
                  "image": {"src_size": src_size, "model_size": list(mimg.size), **pinfo},
                  "ignored": {"phrase": req["phrase"], "hint_source": req["hint_source"],
                              "down_jpg": (None if req["down_jpg_b64"] is None else
                                           f"sent, ignored (bottom_tile "
                                           f"{C.FOREIGN_TILE_NONE!r})")}}
        timing = {**{k: g.get(k) for k in ("pre_s", "gen_s", "model_s", "new_tokens",
                                           "prompt_tokens")},
                  "server_s": round(self.clock() - t0, 6)}
        resp = {"v": C.PROTOCOL_VERSION, "seq": req["seq"], "ok": True, "error": None,
                "raw_text": raw_text, "bins": bins, "step": step, "land": land,
                "parse_ok": bool(nat["ok"]), "latency_s": round(model_s, 6),
                "t_capture": req["t_capture"], "pose": req["pose"],
                "prompt_sha256": _sha_text(prompt_text), "image_sha256": image_sha,
                "model": dict(self.identity), "native": native, "mapping": mapping,
                "timing": timing}
        extra = {"native": native, "mapping": mapping, "timing": timing, "prompt": prompt_text,
                 "parse_reason": nat.get("reason")}
        return resp, False, extra


make_tcp_server = S.make_tcp_server


# --------------------------------------------------------------------------- #
# Building a real server
# --------------------------------------------------------------------------- #
def _name_of(family: str, weights_dir: Path) -> str:
    """The model's name in its id: DroneCATS its folder; RaceVLA the model's
    folder in the repository (drone6_all), not its long run directory."""
    if family == "racevla" and weights_dir.name.startswith("openvla"):
        return weights_dir.parent.name
    return weights_dir.name


def build_family(args, weights: Path):
    fake = bool(getattr(args, "fake_native", None))
    missing = missing_files(args.model, weights, fake=fake)
    if missing and fake:
        raise OSError(f"--fake-native for {args.model}: {missing} not in {weights} (the "
                      f"stand-in reads only the statistics)")
    if missing:
        raise OSError(f"weights not obtained: {missing} not in {weights} (the {args.model} "
                      f"download: {UPSTREAM[args.model]['model'] or 'none published'}; "
                      f"downloading it is a separate, explicit step)")
    if args.model == "cognitivedrone":
        key, stats = load_action_stats(weights / "dataset_statistics.json", args.unnorm_key,
                                       dims=COGNITIVEDRONE_DIMS)
        return CognitiveDroneFamily(stats, key,
                                    instruction=args.command or COGNITIVEDRONE_INSTRUCTION,
                                    horizon_s=args.horizon_s)
    if args.model == "bitvla":
        # its chunk rows are ACTION_DIM wide (BitVLAFamily.parse): statistics
        # of any other dimension are not this checkpoint's
        key, _ = load_action_stats(weights / "dataset_statistics.json", args.unnorm_key,
                                   dims=(ACTION_DIM,))
        return BitVLAFamily(key, instruction=args.command or BITVLA_INSTRUCTION,
                            horizon_s=args.horizon_s)
    if args.model == "aiotvla":
        if not (weights / "head.pt").is_file():
            raise OSError(f"no head.pt in {weights} (python -m training.aiotvla.train --out)")
        return AIOTVLAFamily(horizon_s=args.horizon_s)
    if args.model == "dronecats":
        return DroneCATSFamily.from_dir(
            weights, command=args.command or DRONECATS_COMMAND, executor=args.go_executor,
            max_width=args.max_width, max_new_tokens=args.max_new_tokens,
            plan_max_new_tokens=args.plan_max_new_tokens)
    key, stats = load_action_stats(weights / "dataset_statistics.json", args.unnorm_key)
    return RaceVLAFamily(stats, key, instruction=args.command or RACEVLA_INSTRUCTION,
                         horizon_s=args.horizon_s, gray=not args.keep_color)


def build_real(args, family, weights: Path):
    """Digest first (CPU work: a refusal is cheaper before the model is on
    the card), then the model, then the identity."""
    paths = weight_files(args.model, weights)
    digest, dinfo = S.weights_sha256(paths, Path(args.digest_sidecar), rehash=args.rehash)
    if digest is None:
        raise SystemExit(f"weights_sha256 did not resolve over {[str(p) for p in paths]}: a "
                         f"named weight is missing or unreadable (a download still running?); "
                         f"refusing to serve an unidentified model")
    if args.model == "dronecats":
        model = DroneCATSModel(weights, attn=args.attn, device=args.device,
                               precision=args.precision)
    elif args.model == "aiotvla":
        model = AIOTVLAModel(weights, device=args.device)
        if model.front_source != args.front_source:
            raise SystemExit(f"--front-source {args.front_source}: {weights}/head.pt was trained "
                             f"on the {model.front_source!r} camera (vla_fly --vla-front-source "
                             f"{model.front_source})")
        if abs(model.horizon_s - family.horizon_s) > 1e-9:
            raise SystemExit(f"--horizon-s {family.horizon_s:g}: the checkpoint's label horizon "
                             f"is {model.horizon_s:g} s (fly with --step-as-rate "
                             f"{model.horizon_s:g})")
    elif args.model == "bitvla":
        model = BitVLAModel(weights, device=args.device, code_dir=args.bitvla_code)
    else:
        # RaceVLA and CognitiveDrone: OpenVLA-7B checkpoints, the same loader
        model = RaceVLAModel(weights, precision=args.precision, attn=args.attn,
                             device=args.device)
        if (model.vocab_size, model.n_bins) != (family.vocab_size, family.n_bins):
            raise SystemExit(f"the model's action vocabulary ({model.vocab_size}, "
                             f"{model.n_bins} bins) is not OpenVLA's ({family.vocab_size}, "
                             f"{family.n_bins}): the token reading would be wrong")
    cfg = {**family.describe(), "history_gap_s": args.history_gap_s}
    if args.model == "bitvla":
        # BitVLAModel never passes --attn on (its model class picks its own:
        # bidirectional, use_bi_attn); the identity's attn field stays (the
        # protocol allows eager / sdpa only, vla_link.ATTN_IMPLS), and this
        # says it was not applied
        cfg["attn"] = "n/a (not applied: BitVLA's model class picks its own attention)"
        cfg["code"], cfg["image_pipeline"] = model.code, model.image_pipeline
    if getattr(model, "checkpoint", None) is not None:
        cfg["checkpoint"] = model.checkpoint
    if getattr(family, "csp_slot", False) and hasattr(model, "csp_slot"):
        # where a CSP arm's text goes and the text window (2026-11-18;
        # guardrail/vla_prefix.slot_for reads it from the hello)
        cfg["csp_slot"] = model.csp_slot()
    if getattr(model, "norm_stats", None) is not None and hasattr(family, "stats"):
        ms = (model.norm_stats.get(family.unnorm_key) or {}).get("action") or {}
        cfg["model_norm_stats_agree"] = (
            [float(v) for v in ms.get("q01", [])] == family.stats["q01"]
            and [float(v) for v in ms.get("q99", [])] == family.stats["q99"])
    ident = foreign_identity(args.model, name=_name_of(args.model, weights), folder=weights.name,
                             revision=S.local_hf_revision(weights), digest=digest,
                             precision=args.precision, attn=args.attn,
                             front_source=args.front_source, facts=cfg)
    facts = {"load": model.timing, "digest": dinfo, "weight_files": [p.as_posix() for p in paths],
             "libraries": S.library_versions(), "protocol": C.PROTOCOL_VERSION,
             "server": "demo/vla_server_foreign.py"}
    try:
        from guardrail.manifest import collect_host_evidence
        facts["host"] = collect_host_evidence()
    except Exception:                                              # noqa: BLE001
        facts["host"] = None
    return model, ident, facts


def _fake_outputs(family: str, texts: list[str]) -> list:
    if family == "dronecats":
        return list(texts)
    out = []
    for t in texts:
        try:
            out.append(json.loads(t))
        except ValueError:
            raise SystemExit(f"--fake-native for {family}: {t!r} is not JSON (a list of action "
                             f"token ids; bitvla: a list of rows of 7 numbers)") from None
    return out


def build_arg_parser() -> tuple[argparse.ArgumentParser, argparse.ArgumentParser]:
    """(the parser, its serve subparser: the one main's refusals speak for)."""
    ap = argparse.ArgumentParser(description="foreign drone VLAs behind VLA server protocol v2")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("serve", help="serve one foreign model over TCP")
    p.add_argument("--model", choices=FAMILIES, required=True)
    p.add_argument("--weights", required=True, metavar="DIR",
                   help="the download: DroneCATS's repo folder, RaceVLA's run folder, the "
                        "CognitiveDrone / BitVLA checkpoint folder (REQUIRED_FILES)")
    p.add_argument("--port", type=int, required=True,
                   help="required: AerialVLA's server owns 8790 by default")
    p.add_argument("--host", default=C.DEFAULT_HOST)
    p.add_argument("--log", default=None, help="JSONL of every request and answer (default "
                   "demo/out/vla_server_foreign/<model>_<utc>.jsonl)")
    p.add_argument("--precision", choices=("bf16", "nf4", "int4", "fp16"), default=None,
                   help="bf16 (both), nf4 (bitsandbytes 4-bit) or int4 (torchao int4 "
                        "weight-only, DroneCATS only); quantised DroneCATS keeps its vision "
                        "encoder, projector and lm_head in bf16; aiotvla is fp16 only "
                        "(default bf16, aiotvla fp16)")
    p.add_argument("--attn", choices=S.ATTNS, default="sdpa")
    p.add_argument("--device", default="cuda:0")
    p.add_argument("--front-source", choices=tuple(C.FRONT_SOURCES), default=C.DEFAULT_FRONT_SOURCE,
                   help="the camera the flight sends (vla_fly --vla-front-source): its field of "
                        "view and pitch are the intrinsics' (default vla: VLAFront)")
    p.add_argument("--command", default=None,
                   help="the command template, {target} = 'the <object words>' (default "
                        f"DroneCATS {DRONECATS_COMMAND!r}, RaceVLA {RACEVLA_INSTRUCTION!r}; "
                        "RaceVLA also takes a fixed instruction)")
    p.add_argument("--go-executor", choices=tuple(EXECUTORS), default="paper",
                   help="DroneCATS: how a go becomes a step (default the paper's)")
    p.add_argument("--max-width", type=int, default=640)
    p.add_argument("--max-new-tokens", type=int, default=128)
    p.add_argument("--plan-max-new-tokens", type=int, default=1024)
    p.add_argument("--history-gap-s", type=float, default=HISTORY_GAP_S)
    p.add_argument("--unnorm-key", default=None,
                   help="RaceVLA, CognitiveDrone, BitVLA: the dataset_statistics.json key "
                        "(default its only one)")
    p.add_argument("--horizon-s", type=float, default=1.0,
                   help="RaceVLA, CognitiveDrone, BitVLA: the velocities' step horizon (fly "
                        "with --step-as-rate H); "
                        "aiotvla: must be its checkpoint's label horizon (0.5)")
    p.add_argument("--bitvla-code", default=None, metavar="DIR",
                   help="BitVLA: its repository's openvla-oft folder (github.com/ustcwhy/"
                        "BitVLA), whose model class and action head the loader runs "
                        "(default $BITVLA_OFT_DIR)")
    p.add_argument("--keep-color", action="store_true",
                   help="RaceVLA: send the frame in colour (default grey, as its T265)")
    p.add_argument("--digest-sidecar", default=str(S.SIDECAR_DEFAULT))
    p.add_argument("--rehash", action="store_true")
    p.add_argument("--fake-native", nargs="+", default=None,
                   help="serve a scripted stand-in of these native outputs (DroneCATS JSON "
                        "texts; RaceVLA / CognitiveDrone JSON lists of action token ids; "
                        "BitVLA a JSON list of rows of 7 numbers): identity fake:, no GPU")
    p.add_argument("--fake-delay-s", type=float, default=0.0)
    return ap, p


def main(argv=None) -> int:
    ap, p = build_arg_parser()
    args = ap.parse_args(argv)
    if args.precision is None:
        args.precision = "fp16" if args.model == "aiotvla" else "bf16"
    if (args.precision == "fp16") != (args.model == "aiotvla"):
        p.error(f"--precision {args.precision}: aiotvla runs fp16 only, and fp16 is aiotvla's only")
    if args.fake_native and args.model == "aiotvla":
        p.error("--fake-native: no scripted stand-in for aiotvla (use vla_server_v2 --fake-output)")
    if args.model == "bitvla" and args.precision != "bf16":
        p.error(f"--precision {args.precision}: bitvla loads its bf16 master weights, ternary "
                f"by its own online quantisation (its repository)")
    if args.precision == "int4" and args.model != "dronecats":
        p.error("--precision int4 (torchao) is DroneCATS's only: RaceVLA's OpenVLA loader "
                "takes bf16 or nf4")
    need = PRECISION_PACKAGE.get(args.precision)
    available = bitsandbytes_available() if need == "bitsandbytes" else (
        need is None or package_available(need))
    if need and not args.fake_native and not available:
        p.error(f"--precision {args.precision} needs {need} in this Python environment (the "
                f"PC's dronecats env has neither; on the Jetson use --precision int4: its "
                f"PyPI bitsandbytes wheel has no sm_87 kernels)")
    for k in ("horizon_s", "history_gap_s"):
        v = getattr(args, k)
        if not (math.isfinite(v) and v > 0):
            p.error(f"--{k.replace('_', '-')} must be a positive number of seconds")
    if args.command is not None:
        try:
            command_text("a car", args.command,
                         allow_fixed=args.model in ("racevla", "cognitivedrone", "bitvla"))
        except ValueError as exc:
            p.error(str(exc))
    weights = Path(args.weights)
    if not weights.is_dir():
        p.error(f"--weights {weights}: no such folder")
    try:
        family = build_family(args, weights)
    except (OSError, ValueError) as exc:
        p.error(f"the {args.model} download at {weights}: {exc}")
    if args.fake_native:
        model = ScriptedForeignModel(_fake_outputs(args.model, args.fake_native),
                                     args.fake_delay_s)
        ident, facts = stand_in_identity(args.model), {"fake": True,
                                                       "config": family.describe()}
    else:
        model, ident, facts = build_real(args, family, weights)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    log = args.log or str(ROOT / "demo" / "out" / "vla_server_foreign" /
                          f"{args.model}_{stamp}.jsonl")
    core = ForeignServer(family, model, ident, log, hello_extra=facts,
                         front_source=args.front_source, history_gap_s=args.history_gap_s)
    core.probe_log()
    srv = make_tcp_server(core, args.host, args.port)
    if args.host not in ("127.0.0.1", "localhost", "::1"):
        print(f"[vla-foreign] WARNING: listening on {args.host}, not loopback", flush=True)
    print(f"[vla-foreign] protocol v{C.PROTOCOL_VERSION} on {args.host}:{args.port} model "
          f"{ident['id']} ({ident['precision']}/{ident['attn']}), front {args.front_source} "
          f"({core.camera['camera']}), mapping {MAPPING_RULES[args.model]}, log {log}",
          flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        print(f"[vla-foreign] stopped; {core.counts}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
