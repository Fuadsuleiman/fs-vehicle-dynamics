# Recovery, undo, logs and reporting a problem

## Autosave and crash recovery

While a car is open, suspkin writes a recovery copy a moment after each change: the hardpoint moves, the car data,
the alignment adjusters and setups, the ground clearance points, and the simulation setup. The copy goes to
`~/.suspkin/recovery`, never over your own files.

If the app or the computer stops without the car being saved, the next start offers the copy: when it was written,
which car, and **Recover** or **Discard**. A recovered car opens as unsaved work; your file on disk is not touched
until you save. Saving the car, closing it or opening another removes its copy.

Not recovered: the assignment of CAD parts to bodies (the copy records that one was pending; load the CAD again),
and runs in progress.

## Undo

Ctrl+Z and Ctrl+Y (or Ctrl+Shift+Z) step back and forward through the last 200 changes, across the whole app:
hardpoint edits, Car data, the Simulation's setup values and tyre, and the Setup lab's sliders, copies and resets.
The undo and redo buttons name the step they would take. Inside a text field the keys undo typing, as usual.
Loading another setup clears the Simulation's steps; an older one is then refused with a message, not applied to
the wrong setup.

## Log file

File, Help, About, "Show the log folder". `~/.suspkin/logs/engine.log` records each start, the car opened, saves
and runs, every refused request with its reason, every unexpected error (the window's too), and requests that took
longer than 3 s. It rotates at 1 MB and keeps three old files. Nothing is sent anywhere.

## Report a problem

File, Help, "Report a problem". Type what happened; suspkin writes one zip on this computer with the log files,
the program versions and a short summary of the open car. **The car's own files are included only if you tick the
box.** Tyre files, CAD files and spreadsheets are never included. Send the zip to whoever maintains your copy.

## About and updates

File, Help, About: the app and engine versions, where the data folders are, and whether a newer release exists.
The check asks GitHub's public release list once a day at most and sends nothing about you or the car; it can be
switched off in the same box. suspkin does not install updates by itself: the box links to the download.

## Tests

`tests/unit/test_recovery.py`, `test_logs_update.py`, `test_sim_undo.py`; `desktop/ui/tests/recovery.spec.ts`,
`about.spec.ts`, `undo.spec.ts`.
