# New car, step by step

File, "New car, step by step" (also on the start screen and in Find anything). A sheet that asks for one thing at a
time: each hardpoint's three coordinates, then each car value. It is the hardpoint workbook
(`docs/hardpoint_workbook.md`) without the workbook: the same rows, the same checks, and at the end a real workbook
is written, so nothing is typed twice and the car can still be edited in Excel later.

![One row in hand: the point, where it sits, three fields](../desktop/docs/screenshots/guided-entry.png)

## Using it

1. **Start.** Choose the CAD axes your coordinates are in (which way x, y and z point), the suspension type of
   each axle, and which side of the car you will type. The same axes are used for every point.
2. **One row at a time.** The right side shows the row in hand: what the point is, a drawing of where it sits on
   the corner, and three fields. Type x, y and z, or paste three numbers at once (from CAD or a spreadsheet; commas,
   tabs or spaces). **Next** stores the row and moves on. **Skip** leaves it for later. **Back** returns.
3. **The sheet** on the left lists every row with its values and a mark: done, skipped or still to do. Click any
   row to jump to it. The bar at the top shows how far you are.
4. **Checks as you type.** A point on the wrong side of the car, two points in the same place, a link of an
   unlikely length, a wheel centre at an unlikely height: each is said before you move on. If the value is right,
   "Keep it and go on" accepts it.
5. **Finish.** When the required rows are filled, write the workbook. suspkin reads it back through the workbook
   import, shows its validation, and saves the car.

An unfinished entry is kept (in `~/.suspkin/guided.json`): close the app and it is offered again at the next start.

## What is required

Every hardpoint of the chosen suspension type on one side of each axle, and the car values the workbook marks as
required. The loaded tyre radius is required unless that corner's contact patch point is typed. Everything else can
be skipped; skipped values are listed as assumed where the app uses them.

## Tests

`tests/unit/test_guided.py` and `desktop/ui/tests/guided.spec.ts` (the whole entry of the example car, typed row
by row, opens a car whose hardpoints match the example).
