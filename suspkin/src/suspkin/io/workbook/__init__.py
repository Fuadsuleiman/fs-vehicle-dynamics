"""The suspkin hardpoint workbook (``suspkin.workbook/1``): an Excel template made for suspkin, with a picture of every
point beside its symbol, the Setup of the CAD frame and units, live checks and the car data; and its importer, which
writes hardpoint files and a project exactly as the loader reads them. ``docs/hardpoint_workbook.md``.

* ``spec``: the definitions shared by the template, the importer and the app;
* ``template.write_workbook``: the template; ``fill``: a workbook filled with a car;
* ``reader.import_workbook``: the importer (``detect_format`` tells it from the team's old sheet);
* ``pictures``: the generic corner pictures (``scripts/make_workbook_pictures.py``).
"""
from suspkin.io.workbook.reader import (FORMAT_SUSPKIN, FORMAT_TEAM, Problem, WorkbookError, WorkbookReport,
                                        detect_format, import_workbook, read_workbook, workbook_to_documents)
from suspkin.io.workbook.template import write_workbook

__all__ = ["write_workbook", "import_workbook", "read_workbook", "workbook_to_documents", "detect_format", "Problem",
           "WorkbookError", "WorkbookReport", "FORMAT_SUSPKIN", "FORMAT_TEAM"]
