# Reproducibility release checklist

## Can publish after owner / coauthor review
- [ ] Confirm public-release authorization for firmware, dashboard, photographs and designs
- [x] README covering scope and limitations
- [x] Servo ID map and ESP32 pinout extracted from provided code
- [x] Sanitized ESP32 firmware snapshot (not compiled or hardware tested here)
- [x] MQTT dashboard HTML snapshot (not browser/network tested here)
- [x] Standing summary CSV (servo feedback only)
- [x] Rear push-up summary CSV (servo feedback only)
- [ ] Replace placeholder Wi-Fi credentials in private `secrets.h` (never commit this file)
- [ ] Rotate the Wi-Fi password previously embedded in the original sketch before sharing publicly

## Required for reproducibility; still missing or incomplete
- [ ] Final labelled CAD and STL files for each part (with print orientation and tolerances)
- [ ] STEP or editable CAD source files where release is permitted
- [ ] Assembly guide and photographs / drawings showing linkage geometry
- [ ] Complete BOM with supplier, purchase date, quantities and costs
- [ ] Actual 12 V servo variant / voltage rating confirmation, battery and regulator specifications
- [ ] Electrical diagram: battery, regulator inputs/outputs, servo bus, grounds, fusing and connector ratings
- [ ] Calibration instructions (zero offsets, direction, mechanical stops, linkage range)
- [ ] Firmware library versions, Arduino board configuration, compile test
- [ ] URDF files, meshes and status of physical-linkage approximation
- [ ] MATLAB example trajectories and assumptions if original scripts are shareable
- [ ] Raw experiment time-series, timestamp definitions, sample counts, test protocol, analysis scripts
- [ ] Independent current and voltage measurement validation, or explicit limitation
- [ ] Repeated walking tests / video reference if quantitative locomotion claims will be made
- [ ] Author/coauthor-approved license and CITATION.cff
- [ ] Tag a release that corresponds to a reproducible version of the paper

**Review note:** A link to a repository containing only placeholders does not fully answer Reviewer 3's full-design-files requirement. State availability accurately until the actual files exist.
