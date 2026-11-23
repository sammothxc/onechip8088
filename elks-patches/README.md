# ELKS patches

Changes to ELKS (https://github.com/ghaerr/elks) that onechip8088 uses. ELKS is GPL-2, and so
are these patches. Apply them with `git apply` in an ELKS tree.

- `elks-console-rows.patch` (against master a3d49403, 0.9.3-dev): the direct console takes its
  row count from BIOS data 0040:0084 when it's plausible (25-60) instead of always 25, and
  counts video pages by page size instead of assuming 80x25. Standard 80x25 CGA, EGA and VGA
  come out as before. onechip8088's 128x48 mode (DIP SW2) needs it to use all 48 rows.
