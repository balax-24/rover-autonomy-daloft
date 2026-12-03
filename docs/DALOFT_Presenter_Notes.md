# Presenter notes | Rover Mission Companion

Allow about five minutes. Show the illustrated PDF full-screen.

**1 · Open with the moving landing spot.** “Imagine trying to land on a parking space that keeps moving. Before the aircraft can descend, it has to answer three questions. Is that our rover? Where is its deck right now? Who has control if we lose sight of it?” Point out that the picture is from the simulator.

**2 · Point to the two marks.** “The AprilTag tells us which rover to follow. The QR tells us where to start evaluating the deck. If I hold up the correct QR in the wrong place, the code can still decode. That’s why seeing it alone is never enough to establish a safe landing.”

**3 · Trace the arrows.** Start at the camera, follow its image into the Pi, then point to the flight controller. “The Pi interprets what the camera sees. The flight controller keeps the aircraft stable. The pilot has a direct radio path to that controller.” Pause here for hardware questions.

**4 · Walk through one turn.** As the rover turns, its marker shifts in the camera image. Following keeps the rover in view. Alignment asks a different question: does the aircraft have enough clearance and a sufficiently good view of the intended touchdown point to continue?

**5 · Ask the room what a frozen feed looks like.** Give people a moment. “Often it looks perfectly normal. The pilot needs the age of that observation and the mode the aircraft actually reports.” Explain why a camera disconnect and a complete Pi power loss deserve separate tests.

**6 · Address the altitude question.** If asked whether the system works at 70 metres, explain that a defensible figure needs trials at the printed marker size, actual stream resolution, viewing angle, lighting and rover speed. The team can report a measured range after those trials.

**7 · Close with a concrete request.** “We have a working software baseline and 25 passing regression tests. What we need next is one witnessed bench session with the actual hardware. We want to leave that session with synchronized logs showing what the camera saw, what the Pi decided, and what each controller did.”

For follow-up, use OVERALL_SYSTEM.md for the component map, PROPS_OFF_VALIDATION.md for bench sign-off and SITL_GUIDE.md for firmware simulation. The regression count refers to the local Python suite run on 3 December 2026.
