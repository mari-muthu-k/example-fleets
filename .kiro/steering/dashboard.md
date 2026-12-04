---
inclusion: always
---

# Doctor ROS dashboard in this workspace

- The fleet lives in `hospital_fleets/`, not the workspace root. Always start the dashboard with `-r hospital_fleets`:

  ```text
  uvx --from doctor-ros-mcp==2.0.0 doctor-ros start -r hospital_fleets
  ```

  Without `-r`, the dashboard treats `example-fleets` as the fleet and shows "Not generated yet" for `report.html` and `patient-chart.html`.
- Before starting, check port 8765. If a dashboard is already running there without `-r hospital_fleets` in its command line, stop it first and then start the correct one.
- Kiro credits are read from `.git/doctor-ros/fleets/hospital_fleets-e2ea31ce/credits.yaml`. A committed copy is kept at `hospital_fleets/migration/credits.yaml`; when credits change, update both.
