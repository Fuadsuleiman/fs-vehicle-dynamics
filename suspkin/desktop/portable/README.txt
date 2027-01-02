suspkin, portable version for Windows 10 and 11 (64-bit)
=========================================================

Nothing to install. Keep this whole folder together (suspkin.exe and the engine folder) and start suspkin.exe.

On a shared drive
- Put the folder anywhere on the drive, e.g. P:\<your folder>\suspkin. Everyone with read access can start
  suspkin.exe from there; several people can use it at the same time.
- Save projects wherever you like, including the shared drive (File > Save as). Two people should not edit the
  same project file at the same time: the last save wins.
- Each person's own data stays on their own computer: the example cars are copied to Documents\suspkin the first
  time, simulation runs go to %USERPROFILE%\.suspkin, the CAD cache to %USERPROFILE%\.cache\suspkin.
- The first start over the network can take 10 to 30 seconds while Windows reads the engine; later starts are
  faster.
- To update: replace the whole folder with the new version's folder (when nobody has it open).

Windows may warn the first time
- "Windows protected your PC": More info, then Run anyway (the program is not code-signed yet).
- "Open File - Security Warning" for files on a network drive: Run. Untick "Always ask" to stop the question.
- If nothing happens at all, your IT policy may block programs on network drives: copy the folder to your own
  computer instead, or ask IT to allow it.

suspkin needs Microsoft Edge WebView2, which Windows 10 and 11 already include.
