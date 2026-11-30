# Direct physics contact observer (evaluation only)

This observer runs inside the simulator process; it is never added to the participant
image. It does not publish ROS or Gazebo messages, robot commands, transforms, or
ground truth. The plugin does not change the official scenario, world, models,
collision shapes, surfaces, solver, sensor configuration, or lockstep setting.
Actual RGB streaming must be validated separately from contact observation.

Gazebo 11 calls `ContactManager::PublishContacts()` and then `worldUpdateEnd`, after
ODE has finished writing contact feedback. ODE resets the contact count at the next
collision update. This plugin reads that manager at `WorldUpdateEnd`, once for each
increasing world timestamp, including frames containing no contacts.

Sources: [World update order](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/physics/World.cc),
[contact allocation and publication](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/physics/ContactManager.cc),
[ODE feedback and contact joints](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/physics/ode/ODEPhysics.cc).

The only simulator setter is `ContactManager::SetNeverDropContacts(true)` during
the first update begin, before collision detection. It requests feedback allocation
without relying on a transport subscriber. ODE creates and attaches physical
contact joints independently of whether a feedback object is allocated.

`gazebo_ros` puts `extra_gazebo_args` after its ROS `--` delimiter, so the tested
wrapper puts `/eval/direct_contacts_bin` first in PATH instead. The three-line
`gzserver` shim executes `/usr/bin/gzserver -s/eval/libdirect_contacts.so "$@"`.
All original server arguments and standard system plugins remain present.

## Build and launch

Build with the simulator image, mounting this directory at `/eval`, by running
`bash /eval/direct_contacts_build.sh`. For full evaluation use `run.ps1` with
`-DirectContacts` and preserve the official headless renderer startup. The image
entrypoint starts Xvfb automatically only for its package-name launch command;
a bare `ros2 launch /eval/direct_contacts.launch.py ...` command bypasses that
guard. A full run must verify the renderer and camera publishers/received frames
independently before dispatching the goal.

Environment:

- `GO1_DIRECT_CONTACTS_DIR`: default `/tmp/direct-contacts`, on the simulator's local filesystem.
- `GO1_DIRECT_CONTACTS_WORLD`: default `course_w10`.
- `GO1_DIRECT_CONTACTS_READY_FILE`: optional one-time ready record for the judge on `/eval/results/NAME.contacts.jsonl`.

Output is buffered and flushed every 0.25 simulation seconds:

- `raw.jsonl`: compatible with `contact_review.py`; one frame per physics step,
  forbidden pair forces and their actual contact timestamps, plus min/max timestamps
  across all robot contacts. `read_errors` must remain zero.
- `all-points.csv`: every contact point, including allowed and self contacts,
  original collision order, both body force vectors, and the body1 force norm.
- `status.jsonl`: configuration, ready, periodic last-flushed time, online threshold
  events, and final summary. `read_errors` must be zero before accepting evidence.

For each collision pair, sum the norms of body1 forces over all its contact points,
once. Only robot self contact and foot-floor contact are exempt. The offline reviewer
reconstructs all consecutive samples reaching 5 N; 20 samples at the official
1 ms step qualify as 20 ms. Ground/calf or wall/foot contacts remain forbidden.

After the judge's end time, touch `/tmp/direct-contacts/STOP`, wait for the summary,
then `docker cp` all three files before removing the simulator. The final summary
is written after raw and CSV output has been flushed; all files are then closed. A destroyed
server without a final flush does not supply a complete mission safety proof.

For comparison with legacy transport, record both in the same run and use
`direct_contacts_compare.py`; it requires at least 3 s of overlapping frames,
matching pair membership, forces, and contact timestamps with no missing frames.

## Instrumentation bench scope

`results/direct-observer-smoke/instrumentation-result.json` records a contact-only
bench without a participant container or score. The launch requested camera flags
and lockstep; RGB publishers and received frames were not checked. Its direct-file
launch bypassed the image's Xvfb auto-start guard, so this bench supplies no evidence
of five working camera streams. The validated evidence is the 59,251 contact frames,
including empty frames, the force agreement with transport, and the independent
reconstruction of 52 deliberately induced contact events under a public movement
command. These results remain valid as contact instrumentation checks.
