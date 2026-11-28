#!/usr/bin/env bash
# AP_DDS SITL setup (ARCH-08) for WSL Ubuntu 24.04 + ROS 2 Jazzy - run as user.
# Builds a SEPARATE ArduPilot checkout with DDS enabled, the Micro-XRCE-DDS
# code generator it needs, and a ROS 2 workspace with the micro-ROS agent and
# ardupilot_msgs. The rig's ~/ardupilot (Copter-4.5.7, sitl/setup_sitl.sh) is
# never touched: this script refuses to build into it.
#
#   bash sitl/ap_dds/setup_ap_dds.sh            # all steps, skips finished ones
#   bash sitl/ap_dds/setup_ap_dds.sh --check    # read-only: what is built?
#
# Stage 2 (the Shield's vehicle I/O on AP_DDS, docs/RUNBOOK-ap-dds.md) builds
# Copter-4.7.1 into its OWN checkout and an overlay workspace, from the
# stage-1 clone's objects (no download), and leaves the 4.5.7 build as flown:
#
#   AP_DDS_REF=Copter-4.7.1 ARDUPILOT_URL=~/ardupilot-dds \
#     bash sitl/ap_dds/setup_ap_dds.sh
#
# It installs nothing system-wide. When a prerequisite is missing it prints the
# apt command for the operator and stops (docs/RUNBOOK-ap-dds.md, step 0).
#
# Environment (defaults):
#   AP_DDS_DIR=~/ardupilot-dds      the separate ArduPilot checkout
#                                   (~/ardupilot-dds-471 for Copter-4.7.1)
#   AP_DDS_REF=Copter-4.5.7         the rig's firmware tag, so the AP_DDS path is
#                                   the same autopilot as the MAVROS path; set
#                                   Copter-4.7.1 for stage 2 (/ap/status, the
#                                   parameter services, the DDS takeoff)
#   ARDUPILOT_URL=<github>          a local checkout here clones locally and takes
#                                   every submodule commit from that checkout's
#                                   own objects (and AP_DDS_EXTRA_SRC's): nothing
#                                   is downloaded, waf runs --no-submodule-update
#   AP_DDS_EXTRA_SRC                more local checkouts whose submodule objects
#                                   are read, never changed (4.7.1: ~/ardupilot;
#                                   modules/littlefs is new since 4.6, the
#                                   stage-1 clone lacks its commit, and SITL
#                                   builds the library on every 4.7.1 build)
#   AP_DDS_SKIP_SUBMODULES          submodules left out (default none)
#   GEN_DIR=~/Micro-XRCE-DDS-Gen    ArduPilot's fork of the code generator
#   AP_DDS_WS=~/ap_dds_ws           colcon workspace: micro_ros_agent, ardupilot_msgs
#                                   (~/ap_dds_ws_471 for Copter-4.7.1: ardupilot_msgs
#                                   only, overlaid on AP_DDS_BASE_WS)
#   AP_DDS_BASE_WS=~/ap_dds_ws      (4.7.1 only) the underlay that has the
#                                   micro-ROS agent; it is read, never rebuilt
set -eo pipefail

AP_URL="${ARDUPILOT_URL:-https://github.com/ArduPilot/ardupilot.git}"
AP_DDS_REF="${AP_DDS_REF:-Copter-4.5.7}"
# The rig's pin (sitl/setup_sitl.sh ARDUPILOT_REF / ARDUPILOT_SHA);
# tests/test_ap_dds_adapter.py checks the two files agree.
RIG_REF="Copter-4.5.7"
RIG_SHA="2a3dc4b7bf2507120f7378a7b2fde73185e0c325"
# Stage 2's pin: the bench flight controller's firmware tag (ArduCopter 4.7.1,
# docs/data/fc_bench_20261117/). Only a SITL binary is built from it; no
# flight-controller firmware changes. tests/test_ap_dds_vehicle_io.py pins it.
STAGE2_REF="Copter-4.7.1"
STAGE2_SHA="dbe792162d06cab66c3475fd5556bf7a120f119e"
# The generator tag Copter-4.7.1 itself names (.github/workflows/test_dds.yml,
# Dockerfile); v4.7.2, one typo-fix commit later in the scripts only, also
# builds it. --check prints the local generator's tag beside it.
STAGE2_GEN_TAG="v4.7.1"
BASE_WS=""
if [ "$AP_DDS_REF" = "$STAGE2_REF" ]; then
  AP_DDS_DIR="${AP_DDS_DIR:-$HOME/ardupilot-dds-471}"
  WS="${AP_DDS_WS:-$HOME/ap_dds_ws_471}"
  BASE_WS="${AP_DDS_BASE_WS:-$HOME/ap_dds_ws}"
  EXTRA_SRC="${AP_DDS_EXTRA_SRC-$HOME/ardupilot}"
else
  AP_DDS_DIR="${AP_DDS_DIR:-$HOME/ardupilot-dds}"
  WS="${AP_DDS_WS:-$HOME/ap_dds_ws}"
  EXTRA_SRC="${AP_DDS_EXTRA_SRC-}"
fi
SKIP_SUBS="${AP_DDS_SKIP_SUBMODULES-}"
# A local ARDUPILOT_URL (a checkout on this machine): clone and submodules
# come from its objects and EXTRA_SRC's, so the build needs no network.
LOCAL_SRC=""
SRC_GDS=""
if [ -d "$AP_URL/.git" ]; then
  LOCAL_SRC="$(realpath "$AP_URL")"
  SRC_GDS="$LOCAL_SRC/.git"
  for s in $EXTRA_SRC; do
    [ -d "$s/.git" ] && SRC_GDS="$SRC_GDS $(realpath "$s")/.git"
  done
fi
GEN_DIR="${GEN_DIR:-$HOME/Micro-XRCE-DDS-Gen}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"

if [ "$(realpath -m "$AP_DDS_DIR")" = "$(realpath -m "$HOME/ardupilot")" ]; then
  echo "REFUSED: AP_DDS_DIR is the rig's ~/ardupilot; use a separate checkout"
  exit 64
fi
# Stage 2 never builds into the stage-1 checkout or workspace: checking
# 4.7.1 out there would change the build the stage-1 evidence was flown on.
if [ "$AP_DDS_REF" = "$STAGE2_REF" ] \
   && { [ "$(realpath -m "$AP_DDS_DIR")" = "$(realpath -m "$HOME/ardupilot-dds")" ] \
        || [ "$(realpath -m "$WS")" = "$(realpath -m "$HOME/ap_dds_ws")" ]; }; then
  echo "REFUSED: $STAGE2_REF builds into its own checkout and workspace, not the stage-1 ones"
  exit 64
fi

check() {
  local bin="$AP_DDS_DIR/build/sitl/bin/arducopter"
  echo "checkout : $AP_DDS_DIR ($(git -C "$AP_DDS_DIR" describe --tags --match 'Copter-*' --always 2>/dev/null || echo missing))"
  if [ -x "$bin" ]; then
    echo "binary   : $bin"
    # No `grep -q` / `grep -m1` straight on a pipe here: under pipefail the
    # writer's SIGPIPE makes the pipeline fail after a match (a false '?' and
    # a false "NOT compiled in" on 26 Nov). Collect the output first.
    local banner syms
    banner="$(strings "$bin" | grep -E '^ArduCopter V[0-9]' || true)"
    echo "banner   : ${banner%%$'
'*}"
    # Parameter names are stored split by group ("DDS" + "_ENABLE"), so the
    # literal DDS_ENABLE need not be in the binary. Look for the client class
    # (SITL binaries keep their symbols) or the configure-time define.
    syms="$(nm -C "$bin" 2>/dev/null | grep -c 'AP_DDS_Client' || true)"
    if [ "${syms:-0}" -gt 0 ]; then
      echo "DDS      : compiled in (AP_DDS_Client symbols present)"
    elif grep -qs 'AP_DDS_ENABLED 1' "$AP_DDS_DIR/build/sitl/ap_config.h"; then
      echo "DDS      : compiled in (AP_DDS_ENABLED 1 in build/sitl/ap_config.h)"
    else
      echo "DDS      : NOT compiled in (no AP_DDS_Client symbol, no AP_DDS_ENABLED 1)"
    fi
  else
    echo "binary   : missing"
  fi
  echo "gen      : $(command -v microxrceddsgen || echo "missing ($GEN_DIR/scripts not on PATH)")"
  if [ "$AP_DDS_REF" = "$STAGE2_REF" ]; then
    echo "gen tag  : $(git -C "$GEN_DIR" describe --tags --always 2>/dev/null || echo unknown) ($STAGE2_REF names $STAGE2_GEN_TAG)"
  fi
  if [ -f "$WS/install/setup.bash" ]; then
    echo "workspace: $WS/install ($(ls "$WS/install" | tr '\n' ' '))"
  else
    echo "workspace: missing"
  fi
  if [ -n "$BASE_WS" ]; then
    echo "underlay : $BASE_WS/install (micro-ROS agent: $( [ -d "$BASE_WS/install/micro_ros_agent" ] && echo present || echo missing))"
  fi
}

# Initialise the submodules of work tree $1 path by path. $2 lists the git
# dirs of the same repository in the local sources, space-separated (empty:
# the URLs in .gitmodules); git keeps a submodule named N at
# <git dir>/modules/N, and the first source holding the commit the work tree
# pins is cloned from. $3 prefixes the paths in messages and in the
# SKIP_SUBS match. Nested submodules (modules/mavlink/pymavlink) come from
# the sources' nested git dirs the same way.
sub_update() {
  local wt="$1" srcgds="$2" pfx="$3" key path name sha cand gd childs
  [ -f "$wt/.gitmodules" ] || return 0
  while read -r key path; do
    name="${key#submodule.}"
    name="${name%.path}"
    case " $SKIP_SUBS " in
      *" $pfx$path "*) echo "submodule: $pfx$path skipped (AP_DDS_SKIP_SUBMODULES)"; continue ;;
    esac
    git -C "$wt" submodule init --quiet -- "$path"
    childs=""
    if [ -n "$srcgds" ]; then
      sha="$(git -C "$wt" ls-tree HEAD -- "$path" | awk '{print $3}')"
      gd=""
      for cand in $srcgds; do
        [ -d "$cand/modules/$name" ] || continue
        childs="$childs $cand/modules/$name"
        if [ -z "$gd" ] && git --git-dir="$cand/modules/$name" cat-file -e "$sha^{commit}" 2>/dev/null; then
          gd="$cand/modules/$name"
        fi
      done
      if [ -z "$gd" ]; then
        echo "LOCAL FAIL: $pfx$path commit $sha is in none of the local sources ($srcgds); a download would be needed"
        exit 4
      fi
      git -C "$wt" config "submodule.$name.url" "$gd"
      echo "submodule: $pfx$path $sha from $gd"
    fi
    if ! git -C "$wt" -c protocol.file.allow=always submodule update --quiet -- "$path"; then
      echo "SUBMODULE FAIL: $pfx$path"
      exit 4
    fi
    sub_update "$wt/$path" "${childs# }" "$pfx$path/"
  done < <(git -C "$wt" config -f .gitmodules --get-regexp '^submodule\..*\.path$')
}

if [ "${1:-}" = "--check" ]; then
  export PATH="$PATH:$GEN_DIR/scripts"
  check
  exit 0
fi

# ---- 0. prerequisites (no sudo here: print what to install) ----------------
missing=()
command -v java >/dev/null || missing+=(default-jre)
command -v git >/dev/null || missing+=(git)
[ -f "/opt/ros/$ROS_DISTRO/setup.bash" ] || missing+=("ros-$ROS_DISTRO-ros-base")
command -v colcon >/dev/null || missing+=(python3-colcon-common-extensions)
command -v rosdep >/dev/null || missing+=(python3-rosdep)
if [ "${#missing[@]}" -gt 0 ]; then
  echo "Missing prerequisites. As the operator, run:"
  echo "  sudo apt-get update && sudo apt-get install -y ${missing[*]}"
  exit 2
fi
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"

# ---- 1. Micro-XRCE-DDS-Gen (ArduPilot's fork; ArduPilot's waf calls it) -----
if [ ! -x "$GEN_DIR/scripts/microxrceddsgen" ] || [ ! -d "$GEN_DIR/share" ]; then
  [ -d "$GEN_DIR/.git" ] || git clone --recurse-submodules \
      https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git "$GEN_DIR"
  # The fork pins Gradle 7.6, which cannot run on Java 21 (Ubuntu 24.04's
  # default-jre: "Unsupported class file major version 65"). With Java >= 20
  # move the wrapper in this separate clone to Gradle 8.5 (the first release
  # that runs on Java 21) and replace the `classifier` property Gradle 8
  # removed. Only $GEN_DIR is changed; nothing system-wide.
  java_major="$(java -version 2>&1 | sed -nE '1s/.*version "([0-9]+).*/\1/p')"
  if [ "${java_major:-0}" -ge 20 ] \
     && grep -q 'gradle-7\.' "$GEN_DIR/gradle/wrapper/gradle-wrapper.properties"; then
    echo "Java $java_major: Micro-XRCE-DDS-Gen wrapper -> Gradle 8.5 (Gradle 7 cannot run on Java >= 20)"
    sed -i 's#gradle-7\.[0-9.]*-bin\.zip#gradle-8.5-bin.zip#' \
      "$GEN_DIR/gradle/wrapper/gradle-wrapper.properties"
    find "$GEN_DIR" -name build.gradle -exec \
      sed -i -E 's/^(\s*)classifier( *=)? */\1archiveClassifier = /' {} +
  fi
  (cd "$GEN_DIR" && ./gradlew assemble)
fi
export PATH="$PATH:$GEN_DIR/scripts"
command -v microxrceddsgen >/dev/null || { echo "microxrceddsgen not on PATH"; exit 1; }

# ---- 2. the separate ArduPilot checkout, built with DDS ---------------------
if [ ! -d "$AP_DDS_DIR/.git" ]; then
  if [ -n "$LOCAL_SRC" ]; then
    # A local clone copies the source's objects (hard links): the source
    # checkout is read, never changed.
    git clone --quiet --no-checkout "$LOCAL_SRC" "$AP_DDS_DIR"
  else
    git clone "$AP_URL" "$AP_DDS_DIR"
  fi
fi
git -C "$AP_DDS_DIR" fetch --tags --quiet origin
git -C "$AP_DDS_DIR" checkout --quiet "$AP_DDS_REF"
echo "AP_DDS checkout: $(git -C "$AP_DDS_DIR" describe --tags --always) = $(git -C "$AP_DDS_DIR" rev-parse HEAD)"
# The default ref is the rig's firmware: hold it to the same commit
# sitl/setup_sitl.sh pins (ARDUPILOT_SHA there), so "the same autopilot as the
# MAVROS path" is checked, not assumed. A moved tag stops the build.
if [ "$AP_DDS_REF" = "$RIG_REF" ]; then
  head="$(git -C "$AP_DDS_DIR" rev-parse HEAD)"
  if [ "$head" != "$RIG_SHA" ]; then
    echo "PIN FAIL: $AP_DDS_REF resolved to $head, expected $RIG_SHA (sitl/setup_sitl.sh)"
    exit 3
  fi
  echo "pin      : $AP_DDS_REF = $RIG_SHA (same commit as sitl/setup_sitl.sh)"
fi
if [ "$AP_DDS_REF" = "$STAGE2_REF" ]; then
  head="$(git -C "$AP_DDS_DIR" rev-parse HEAD)"
  if [ "$head" != "$STAGE2_SHA" ]; then
    echo "PIN FAIL: $AP_DDS_REF resolved to $head, expected $STAGE2_SHA"
    exit 3
  fi
  echo "pin      : $AP_DDS_REF = $STAGE2_SHA (stage 2)"
fi
if [ -z "$LOCAL_SRC" ] && [ -z "$SKIP_SUBS" ]; then
  git -C "$AP_DDS_DIR" submodule update --init --recursive --quiet
else
  sub_update "$AP_DDS_DIR" "$SRC_GDS" ""
fi
# ArduPilot's waf needs its Python modules (empy, pexpect, future); the rig's
# ~/venv-ap from sitl/setup_sitl.sh has them, so it is read, not changed.
PYBIN=python3
[ -x "$HOME/venv-ap/bin/python" ] && PYBIN="$HOME/venv-ap/bin/python"
# 4.5's option is --enable-dds (lower case; --enable-DDS is refused as
# "no such option"); from 4.6 the option comes from build_options.py's
# Feature 'DDS' as --enable-DDS. Read it off the checkout's wscript. With
# local sources (or a skipped submodule) waf runs --no-submodule-update, so
# its own submodule step cannot fetch: the checkout above is what builds.
DDS_FLAG=--enable-DDS
grep -q "'--enable-dds'" "$AP_DDS_DIR/wscript" && DDS_FLAG=--enable-dds
WAF_SUB=()
if [ -n "$LOCAL_SRC" ] || [ -n "$SKIP_SUBS" ]; then
  WAF_SUB=(--no-submodule-update)
fi
# The log goes to a file so a failure is not hidden behind a pipe; the
# binary is checked afterwards.
build_log="$AP_DDS_DIR/build_ap_dds.log"
if ! (cd "$AP_DDS_DIR" && "$PYBIN" ./waf configure --board sitl "$DDS_FLAG" "${WAF_SUB[@]}" \
      && "$PYBIN" ./waf copter) >"$build_log" 2>&1; then
  tail -n 25 "$build_log"
  echo "BUILD FAIL: ArduCopter SITL with DDS (full log: $build_log)"
  exit 1
fi
tail -n 5 "$build_log"
[ -x "$AP_DDS_DIR/build/sitl/bin/arducopter" ] \
  || { echo "BUILD FAIL: $AP_DDS_DIR/build/sitl/bin/arducopter missing"; exit 1; }

# ---- 3. ROS 2 workspace: micro-ROS agent + ardupilot_msgs -------------------
mkdir -p "$WS/src"
PKGS=(--packages-up-to micro_ros_agent ardupilot_msgs)
if [ -n "$BASE_WS" ]; then
  # Overlay: only ardupilot_msgs from this checkout (4.7.1 adds Status,
  # Takeoff, ...), on top of the underlay's micro-ROS agent. The agent
  # forwards the client's serialized data and does not need these types.
  [ -f "$BASE_WS/install/setup.bash" ] && [ -d "$BASE_WS/install/micro_ros_agent" ] \
    || { echo "no micro-ROS agent in $BASE_WS/install - build the default (4.5.7) workspace first"; exit 1; }
  # shellcheck disable=SC1091
  source "$BASE_WS/install/setup.bash"
  PKGS=(--packages-select ardupilot_msgs --allow-overriding ardupilot_msgs)
else
  [ -d "$WS/src/micro-ROS-Agent" ] || git clone -b "$ROS_DISTRO" \
      https://github.com/micro-ROS/micro-ROS-Agent.git "$WS/src/micro-ROS-Agent"
  [ -d "$WS/src/micro_ros_msgs" ] || git clone -b "$ROS_DISTRO" \
      https://github.com/micro-ROS/micro_ros_msgs.git "$WS/src/micro_ros_msgs"
fi
# ardupilot_msgs from the SAME checkout the firmware was built from, so the
# service and message definitions match what AP_DDS serves.
ln -sfn "$AP_DDS_DIR/Tools/ros2/ardupilot_msgs" "$WS/src/ardupilot_msgs"
if ! rosdep check --from-paths "$WS/src" --ignore-src -y >/dev/null 2>&1; then
  echo "rosdep reports missing system dependencies. As the operator, run:"
  echo "  rosdep install --from-paths $WS/src --ignore-src -y"
  exit 2
fi
# ROS 2 Jazzy's CMake helpers import catkin_pkg from the system Python
# (/usr/bin/python3, 3.12). A user-level python3 earlier on PATH (e.g.
# ~/.local/bin/python3.11) lacks it and fails with "No module named
# 'catkin_pkg'", so the interpreter is pinned. The log goes to a file so a
# failed package stops this script.
ws_log="$WS/colcon_build_ap_dds.log"
if ! (cd "$WS" && colcon build --symlink-install \
      "${PKGS[@]}" \
      --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
                   -DPYTHON_EXECUTABLE=/usr/bin/python3) >"$ws_log" 2>&1; then
  tail -n 25 "$ws_log"
  echo "BUILD FAIL: colcon workspace $WS (full log: $ws_log)"
  exit 1
fi
tail -n 5 "$ws_log"

check
