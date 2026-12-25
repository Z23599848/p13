# P13 data laboratory — interface design

## Reference projects (design research, not bundled dependencies)

- NASA Open MCT: https://nasa.github.io/openmct/docs/about-open-mct/
  Inspired the workspace navigation, separately arranged panels and inspector.
- Grafana: https://grafana.com/docs/grafana/latest/visualizations/panels-visualizations/
  Inspired modular status cards and consistent panel boundaries.
- Apache ECharts: https://echarts.apache.org/en/feature.html
  Reviewed as an option for general data display; not adopted in this edition.

The UI is an original, dependency-free implementation. No upstream source,
assets, branding or operational plugins have been copied or installed.
No flight commands, predictions, maps or live vehicle connections were added.
The legacy model remains unvalidated and isolated from the portable archive.

## Controller recordings

The comparison panel supports P13, PX4 and ArduPilot. A dashed reference
and a solid active trace share elapsed-time axes. The selector and table
refer to the active trace. [Supported fields and limits](controller-logs.md).

## Interaction model

The original row order is preserved, with at most 50 rendered rows per page.
Sample selection is explicit and keyboard-operable; jumping to a sample
opens the corresponding page and focuses its button. Clear and failed
imports clear prior selection. The file size and source cards describe
the attempted import, while validation status describes format acceptance.
Theme and compact-row controls are session-local; nothing is persisted or uploaded.
The portable version has only in-document navigation.

## Recorded verification (2026-12-25 UTC)

32 Python and 15 Node tests passed locally, including bounded sample number
and file-size presentation checks. An isolated Chrome instance opened the
extracted portable archive directly over file://. The browser smoke test
verified synthetic data, sample inspection, pressed state, both themes,
compact mode, clearing, a 101-row CSV import, bounded pagination, jumping
to the last row and focus, invalid sample rejection and invalid-file reset.
Document width checks passed at 1440, 1024, 768, 390 and 320 CSS pixels.
This is not a full accessibility audit, visual regression suite or
cross-browser certification. No claim of NASA/SpaceX affiliation is made.
