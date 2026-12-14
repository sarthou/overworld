---
venue: RAL
year: 2023
repo: sarthou__overworld
url: https://github.com/sarthou/overworld
commit: b18cb40
paper: "Overworld: Assessing the Geometry of the World for Human-Robot Interaction"
languages: C++, C, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/check_facts.py, docker/demo.launch, docker/overworld_aabb.patch
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: bundled (tutorial robot Eve, ADREAM building, tutorial ontologies) + common_ground_ontology meshes (cloned)
demo: "headless (Xvfb + Mesa) Overworld + Ontologenius: fake perception of a low table, two mugs and the human Steve; checks the geometric and perspective-taking facts written into the robot's ontology"
run_command: docker build --progress=plain -t osrr/sarthou__overworld:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=80 osrr/sarthou__overworld:demo
result: partial
result_detail: "demo PASS in 35 s (2 runs): mug_1 isOnTopOf table_1 (no false isOnTopOf for table/floor mug), eve_eye isPerceiving steve, steve_eye isPerceiving eve, steve isLookingAt mug_1+table_1 from Steve's rendered segmentation view; isOnTopOf only after patching an upstream bug; paper's experiments (real-robot scenarios, timings) not reproduced"
fixes: built with focal gcc 9 (gcc 10 C++20 breaks Boost 1.71 signals2 in ROS tf); -Wno-volatile for PhysX -Werror under C++20; shallow PhysX clone via FETCHCONTENT_SOURCE_DIR_PHYSX; added libxrandr-dev; window icon docs/images/overworld_light.png copied (missing file = segfault); patch so object AABBs are refreshed (setAabb never called -> no isOnTopOf/isInContainer) and getLocalAABB no longer starts from uninitialised PxBounds3; Ontologenius v0.4.6 + pinned common_ground_ontology; demo uses LowTable/Mug (CG Cube mesh cube.stl missing)
image_size: 4.45 GB
build_minutes: 6
work_minutes: 120
date: "2026-12-14"
---

## Summary
Overworld is a ROS geometric situation-assessment component: perception modules feed robot joints,
objects and humans into an internal 3D world (at HEAD: NVIDIA PhysX 5.5 + its own OpenGL renderer;
the 2023 paper used Bullet), and per agent it computes symbolic facts (`isOnTopOf`, `isInContainer`,
`isPerceiving`, `isLookingAt`, `hasIn*Hand`, ...) that are stored in the Ontologenius knowledge base,
one ontology per agent (perspective taking). The HEAD (2025) builds on ROS 1 Noetic in Docker with
Ontologenius v0.4.6 after compiler and build-flag fixes. A headless demo (Xvfb + Mesa llvmpipe, CPU
only) runs Overworld with the tutorial robot Eve in the ADREAM building, publishes fake perceptions
of a table, two mugs and the human Steve, and checks the facts in Ontologenius: all six checks pass,
including Steve's visibility facts computed from his rendered segmented view. `isOnTopOf` only works
after a small patch (in `docker/`), because the PhysX port never fills the objects' AABBs. Marked
`partial` because of that core-feature patch and because the paper's evaluation (real robot scenarios
and timings) was not reproduced; the demo is a functional check of the method.

## Repository
- Single shallow commit `b18cb40` ("update to ontologenius 0.4.6", 2025-08-27), package v0.2.0; C++20,
  `CMakeLists.txt` FetchContent's PhysX `106.4-physx-5.5.0`; `cmake/BuildROS1.cmake` / `BuildROS2.cmake`
  but `src/Nodes/overworld.cpp` uses ROS 1 APIs directly, so ROS 1 Noetic was used.
- Dependencies: Ontologenius (>= 0.4.6, built from source), common_ground_ontology, glm, glfw3,
  assimp, freetype, tinyxml/tinyxml2, OpenCV, tf2, pluginlib. No upstream Dockerfile; CI targets
  noetic on ubuntu-20.04.
- Launch files in `launch/` are ROS 1 XML (tutorials with GUI windows and `joint_state_publisher_gui`).
- No neural networks; no training.

## Steps
1. Read README, CMake, launch/config files, tutorials in `docs/`. Chose `ros:noetic-perception-focal`.
   All builds limited to 3 jobs (`catkin_make -j3`, `MAKEFLAGS=-j3`); every container run with
   `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only).
2. First Dockerfile with gcc 10 (C++20). FetchContent's full PhysX clone took ~9 min, then
   `FdUnixSync.cpp:110: error: '++' expression of 'volatile'-qualified type is deprecated [-Werror=volatile]`
   (PhysX builds with `-Werror`, C++20 mode forced by Overworld). Fix: `-DCMAKE_CXX_FLAGS=-Wno-volatile`;
   PhysX shallow-cloned in the image and passed with `-DFETCHCONTENT_SOURCE_DIR_PHYSX=/opt/physx`.
3. Iterated in a dev container with a persisted build dir. gcc 10:
   `boost/signals2/detail/auto_buffer.hpp:145: error: no type named 'pointer' in 'class std::allocator<...>'`
   (C++20 libstdc++ removed it; Boost 1.71 via ROS `tf`). Switched to focal's gcc 9 (`-std=gnu++2a`),
   which compiles everything. Then `glfw3native.h: fatal error: X11/extensions/Xrandr.h` -> `libxrandr-dev`.
4. Demo, first runs: `overworld_node` segfaulted in `owds::Window::Window` (glfwSetWindowIcon with a NULL
   image): the window icon is loaded at run time from `docs/images/overworld_light.png`, which my
   selective COPY had left out -> copied. `isPerceiving` facts appeared, but no object facts.
5. Object facts: (a) `FactsCalculator::isOnTopfOf` requires the class `Support` and valid AABBs;
   `Entity::setAabb` is never called anywhere in HEAD, so `isOnTopOf` / `isInContainer` can never be
   produced. `docker/overworld_aabb.patch` refreshes each located object's AABB from
   `engine_->world.getAABB(worldId)` in `SituationAssessor` before `computeObjectsFacts`; it also
   initialises `PxBounds3` in `Actor::getLocalAABB` (the `getBoundingBox` service returned values like
   4e31). (b) The Python feeder dropped the first `addInheritage` messages (stamped publisher not yet
   connected): types are re-sent until `getUp` shows them. (c) The CG class `Cube` points to
   `meshes/furnitures/cube.stl`, which does not exist in common_ground_ontology -> `[StlLoader] Fail to open
   file ... cube.stl` and segfault in `physx::Actor::setupPhysicsShape`. (d) Small default cubes (2.5 cm)
   stacked got `isOnTopOf` in both directions (threshold 8 cm, no ordering). The demo therefore uses
   the CG `LowTable` (IKEA Lack mesh, 0.45 m) and `Mug` meshes.
6. `steve isLookingAt` initially missing: Steve's `/steve/view` image was a single colour. Sensor poses use
   the optical convention (z forward); with head quaternion (-0.5,-0.5,0.5,0.5) Steve looks along -x and
   the rendered view shows Eve and the building (9257 colours); `isLookingAt` facts appear. Mesa llvmpipe
   prints a few `GL_INVALID_OPERATION in glBindFramebuffer(non-gen name)` at start-up, harmless.
7. Final image built from the Dockerfile (5.6 min incl. PhysX), default `docker run` PASS twice
   (35 s each) as non-root user `owds`.

## Result
```
[demo] object classes declared in Ontologenius: True
[demo] fact: mug_1 isOnTopOf table_1
[demo] fact: eve_eye isPerceiving steve
[demo] fact: steve isLookingAt mug_1, table_1
[demo] fact: steve_eye isPerceiving eve, myself
[demo] check mug_1 isOnTopOf table_1        ok
[demo] check table_1 on top of nothing      ok
[demo] check mug_2 on top of nothing        ok
[demo] check eve_eye isPerceiving steve     ok
[demo] check steve_eye isPerceiving eve     ok
[demo] check steve isLookingAt mug_1        ok
[demo] Overworld fact updates (from its log):
[ADD] eve : mug_1 - isOnTopOf - table_1
[ADD] eve : eve_eye - isPerceiving - steve
[ADD] eve : steve_eye - isPerceiving - eve
[ADD] steve : eve_eye - isPerceiving - steve
[ADD] steve : steve_eye - isPerceiving - eve
[ADD] eve : steve - isLookingAt - mug_1
[ADD] eve : steve - isLookingAt - table_1
[demo] RESULT: PASS
real	0m35.171s
```

## How to reproduce
```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/sarthou__overworld.git
cd sarthou__overworld
docker build --progress=plain -t osrr/sarthou__overworld:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/sarthou__overworld:demo
# keep logs and facts.json:
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e OWDS_DEMO_OUT=/out -v <out>:/out osrr/sarthou__overworld:demo
```
(`<out>` must be writable by uid 1000.) Optional: `OWDS_DEMO_SECONDS` (perception duration, default 20).

## Limitations / notes
- HEAD is not the paper's code base: the engine moved from Bullet to PhysX + OpenGL. The paper's
  experiments (real robot/human scenarios, computation-time measurements) need robot data and
  perception modules that are not available; only a functional fact-level demo was run.
- `isOnTopOf` / `isInContainer` need `docker/overworld_aabb.patch` (upstream bug in the PhysX port;
  worth reporting). `isInContainer` was not exercised. `hasIn*Hand` is only computed for human agents.
- CPU only (Mesa llvmpipe, PhysX CPU fallback: "GPU solver pipeline failed, switching to software");
  the main loop reports being late by 0.1-2 s with software rendering. GPU rendering would need a real
  X server with the NVIDIA driver; not attempted.
- common_ground_ontology bug: class `Cube` references a missing `cube.stl` (crashes Overworld).
- Overworld writes cooked meshes to the fixed path `/tmp/overworld` (upstream behaviour).
- Network needed at build time (GitHub clones of Ontologenius, common_ground_ontology, PhysX).

## Reviewer note (main session, 2026-12-14)
Partial confirmed. The demo shows the fact types qualitatively (isOnTopOf, isPerceiving, isLookingAt) in a hand-built scene. isOnTopOf needed a source patch, because Entity::setAabb is never called at HEAD. The paper's real-robot scenarios and timing results were not run, and HEAD uses PhysX rather than the Bullet engine the paper used.
