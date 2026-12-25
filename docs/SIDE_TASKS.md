# Hung side tasks of the ECU are stopped

The command line, accelerometer, dashboard and SD logger tasks do nothing the car needs, and
they run below all tasks that do. An endless loop in one of them still takes all the time
of the ones below it, for example of the log, for as long as the car is on.

Every 100 ms the error task adds up the processor time each of these four had in the last
second (`app/tasks/side_task_guard.c`). Over 800 ms the task is suspended until the next
start of the ECU:

- event `SIDE_TASK_STOPPED` in `EVT###.CSV`, value 1 command line, 2 accelerometer,
  4 dashboard, 8 logger (added up; the logger cannot write its own),
- bit 5 of byte 3 of `0x6F0`,
- `tasks` on the command line names it.

Nothing else changes: no fault, no torque cut. No other task is ever suspended, whatever it
does. After an update stopped the scheduler, the second starts again.

So that normal work stays far below 800 ms:

- The command line hands its output to the UART interrupt and sleeps. Before, it waited for
  every byte. Output that does not go out for 100 ms is dropped, as before.
- The logger sleeps while the card is busy (after 2 ms), and for 20 ms after every 40 ms of
  uninterrupted reading or writing. No time-out changed. Finding a free number on a card
  with many sessions takes about half as long again.
- `sdcard init|mount|write|read|soak` are refused while the car is ready to drive.

Test: `make -C ECU/host_tests kernel-test` runs an endless loop in each of the four on the
real kernel, next to tasks with the priority and period of the car's tasks, and the longest
normal work: 600 lines of output, 40 sessions on a card, `sdcard soak 100`, a card that
never gets ready and no card.
