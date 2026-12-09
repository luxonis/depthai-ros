^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_descriptions
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Add a board-derived camera and IMU model catalog, including OAK-4 mappings, with URDF generation and comparison tools.
* Separate sensor geometry from visual meshes while preserving legacy poses, model selection and optional frame aliases.
* Share model, custom Xacro and IMU selection with the bridge; expose TF prefixes and optical/native IMU frames.
* Isolate description arguments between camera launches and reject nonfinite mounting poses and URDF origins.
* Add an RViz model gallery and an IMU coordinate diagnostic.
