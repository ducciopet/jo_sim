# ForeLab camera / LiDAR extrinsics check (18/12/2026, user: "è cambiato il design del robot quindi le cloud devono essere propriamente allineate")
Data: steady sequence, robot still, 6 depth/scan pairs (t0+60 s every 20 s). Scripts: eval/scripts/forelab/cam_lidar_align.py (pairs), calib/floor_planes.py, calib/floor_planar_icp.py, calib/proj_check_gt.py.
- Floor plane in the VLP-16 frame: velodyne 1.079 m above the floor (tf_static: 0.373 + 0.652 = 1.025), LiDAR pitched 1.13 deg, roll 0.29 deg.
- Floor plane of the D435 depth (moved with tf_static): pitch 3.89 deg, roll -0.25 deg; camera 0.705 m above the floor (tf_static 0.651).
- Camera correction in the velodyne frame (floor alignment, then planar ICP on structure 0.3-2 m above the floor): rpy -0.54 / -2.76 / -0.88 deg, camera origin shift (-0.130, +0.029, +0.008) m. Corrected T_velodyne_depthoptical: T_velodyne_depthopt_corrected_steady.npy.
- Camera in base_link: tf_static (0.336, -0.045, 0.278), rpy (-89.99, 0.14, -90.01) -> corrected (0.212, -0.014, 0.343), rpy (-86.11, -0.10, -90.92).
- Independent check (not used in the estimate): mocap people projected into the colour image: with tf_static feet/heads ~55 px too high; with the correction on the feet and helmets (frame t=1797344410344412354).
- NOT YET APPLIED to any run. Every ForeLab run so far (SINS, LV-DOT, Xu, Xu+YOLO, Dynablox, M-detector) used the bag's tf_static / the May URDF values.
