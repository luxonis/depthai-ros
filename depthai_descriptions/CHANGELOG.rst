^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_descriptions_v3
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Reject nonfinite camera mounting poses and generated URDF origins, including direct Xacro use.
* Add a board-derived camera and IMU model catalog with scripts to generate and compare URDF geometry.
* Separate physical sensor geometry from visual mesh aliases and offsets, including OAK-4 model mappings.
* Retain legacy poses, model selection and optional frame aliases for compatibility with existing installations.
* Share model, fallback, custom Xacro and IMU selection policies between launch files and the bridge description resolver.
* Expose TF prefix and optical/native IMU frame selection and isolate description arguments between camera launches.
* Add an RViz model gallery and an IMU coordinate diagnostic.
* Add catalog, resolver, launch, legacy compatibility and coordinate-conversion tests, with the required runtime and test dependencies.
