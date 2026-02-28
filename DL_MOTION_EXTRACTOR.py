from Default_interfaces import Default_node_interface
import cv2
import numpy as np
from scipy.spatial import cKDTree
import torch
from torch.amp import autocast
from lightglue import SuperPoint
from scipy.spatial.transform import Rotation as R_scipy


class DL_MOTION_FROM_IMAGES_EXTRACTOR(Default_node_interface):
    def __init__(self, params=None):
        # 1. Настройка устройства
        if torch.cuda.is_available():
            self.device = 'cuda'
            torch.backends.cudnn.benchmark = True
            print(f"[MotionExtractor] Using GPU: {torch.cuda.get_device_name(0)}")
        else:
            self.device = 'cpu'
            print("[MotionExtractor] GPU not found, using CPU")

        # 2. Параметры накопления
        self.buffer_size = params.get('buffer_size', 5) if params else 5
        self.motion_buffer = []  # Буфер для накопления (R, T)
        self.frame_counter = 0

        # 3. Инициализация модели
        self.sp_extractor = SuperPoint(max_num_keypoints=500).eval().to(self.device)

        # 4. Параметры камеры
        self.K = None
        self.is_initialized = False
        self.fov_horizontal_deg = 70

        # 5. Прогрев модели
        self._warmup()

    def _warmup(self):
        """Прогрев модели для стабильной работы на GPU"""
        dummy_input = torch.zeros(1, 1, 214, 214).to(self.device)
        with torch.no_grad():
            with autocast('cuda', enabled=(self.device == 'cuda')):
                _ = self.sp_extractor.extract(dummy_input)
        print("[MotionExtractor] Model warmed up")

    def _compute_K_matrix(self, width, height):
        """Расчёт матрицы внутренних параметров"""
        fov_rad = np.deg2rad(self.fov_horizontal_deg)
        focal_length = (width / 2) / np.tan(fov_rad / 2)
        cx, cy = width / 2, height / 2
        return np.array([
            [focal_length, 0, cx],
            [0, focal_length, cy],
            [0, 0, 1]
        ], dtype=np.float32)

    def _extract_features(self, image_bgr):
        """
        Извлечение признаков для одного изображения.
        """
        if image_bgr is None:
            return None, None

        gray_cv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)

        tensor_gray = torch.from_numpy(gray_cv).float() / 255.0
        tensor_gray = tensor_gray.unsqueeze(0).unsqueeze(0)
        tensor_gray = tensor_gray.to(self.device)

        with torch.no_grad():
            with autocast('cuda', enabled=(self.device == 'cuda')):
                output = self.sp_extractor.extract(tensor_gray)

        if isinstance(output, list):
            output = output[0]

        keypoints = output['keypoints']
        descriptors = output['descriptors']

        if len(keypoints) == 0:
            return None, None

        return keypoints[0].cpu().numpy(), descriptors[0].cpu().numpy()

    def _normalize_composed_motion(self, R_total, T_total, buffer_size):
        """
        Нормализация суммарного движения на размер буфера.
        Возвращает среднее движение за 1 кадр.
        """
        # 1. Трансляция: простое деление
        T_avg = T_total / buffer_size

        # 2. Ротация: нельзя просто разделить матрицу!
        # Конвертируем матрицу -> кватернион -> угол-ось
        r_scipy = R_scipy.from_matrix(R_total)
        quat = r_scipy.as_quat()

        # Получаем угол поворота (в радианах) и ось
        # as_rotvec() возвращает вектор [axis_x * angle, axis_y * angle, axis_z * angle]
        rot_vec = r_scipy.as_rotvec()

        # Делим угол на buffer_size (сохраняя направление оси)
        rot_vec_avg = rot_vec / buffer_size

        # Конвертируем обратно в матрицу
        R_avg = R_scipy.from_rotvec(rot_vec_avg).as_matrix()

        return R_avg, T_avg

    def _compose_rotations(self, R_list):
        """
        Композиция (перемножение) матриц поворота.
        R_total = R1 @ R2 @ ... @ Rn
        """
        if not R_list:
            return np.eye(3)

        R_total = R_list[0]
        for R in R_list[1:]:
            R_total = R_total @ R
        return R_total

    def _sum_translations(self, T_list):
        """
        Суммирование векторов трансляции.
        """
        if not T_list:
            return np.zeros((3, 1))
        return np.sum(T_list, axis=0, keepdims=True).T

    def estimate_camera_motion(self, keypoints1, keypoints2, descriptors1, descriptors2, K):
        """
        Оценка движения для одной пары кадров.
        """
        if len(keypoints1) < 5 or len(keypoints2) < 5:
            return None

        tree = cKDTree(descriptors2)
        distances, indices = tree.query(descriptors1, k=2)

        good_matches = []
        for idx, (dist1, dist2) in enumerate(zip(distances[:, 0], distances[:, 1])):
            if dist1 < 0.75 * dist2:
                good_matches.append((keypoints1[idx], keypoints2[indices[idx][0]]))

        if len(good_matches) < 5:
            return None

        src_pts = np.float32([kp1 for kp1, _ in good_matches])
        dst_pts = np.float32([kp2 for _, kp2 in good_matches])

        src_pts_norm = cv2.undistortPoints(
            src_pts.reshape(-1, 1, 2), K, None, P=K
        ).reshape(-1, 2)
        dst_pts_norm = cv2.undistortPoints(
            dst_pts.reshape(-1, 1, 2), K, None, P=K
        ).reshape(-1, 2)

        E, mask = cv2.findEssentialMat(
            src_pts_norm, dst_pts_norm,
            K,
            method=cv2.RANSAC,
            prob=0.999,
            threshold=0.5
        )

        if E is None:
            return None

        _, R, T, _ = cv2.recoverPose(E, src_pts_norm, dst_pts_norm, K)
        return R, T

    def __call__(self, Simulation_loop_handler):
        img_old = Simulation_loop_handler.loop_memory_dict.get('pre_last_gotten_image')
        img_new = Simulation_loop_handler.loop_memory_dict.get('last_gotten_image')

        if img_old is None or img_new is None:
            return None

        # Инициализация K
        if not self.is_initialized:
            h, w = img_new.shape[:2]
            self.K = self._compute_K_matrix(w, h)
            self.is_initialized = True
            print(
                f"[MotionExtractor] Camera K initialized: {w}x{h}, FOV={self.fov_horizontal_deg}°, Buffer={self.buffer_size}")

        # 1. Обработка текущей пары кадров
        old_kp, old_desc = self._extract_features(img_old)
        new_kp, new_desc = self._extract_features(img_new)

        if old_kp is None or new_kp is None:
            self.frame_counter += 1
            if self.frame_counter >= self.buffer_size:
                self.frame_counter = 0
                self.motion_buffer.clear()
            return None

        # 2. Оценка движения
        motion_result = self.estimate_camera_motion(
            old_kp, new_kp,
            old_desc, new_desc,
            self.K
        )

        # 3. Накопление результата
        if motion_result is not None:
            R, T = motion_result
            self.motion_buffer.append((R, T))
            print(
                f"[MotionExtractor] Frame {self.frame_counter + 1}: Motion estimated, buffer: {len(self.motion_buffer)}/{self.buffer_size}")
        else:
            print(f"[MotionExtractor] Frame {self.frame_counter + 1}: Motion estimate failed")

        self.frame_counter += 1

        # 4. Проверка: накопилось ли N движений?
        if len(self.motion_buffer) >= self.buffer_size:
            R_list = [item[0] for item in self.motion_buffer]
            T_list = [item[1] for item in self.motion_buffer]

            # 5. Суммирование/Композиция
            R_total = self._compose_rotations(R_list)
            T_total = self._sum_translations(T_list)

            # 6. ✅ НОРМАЛИЗАЦИЯ: Делим на размер буфера для получения среднего движения
            R_avg, T_avg = self._normalize_composed_motion(R_total, T_total, self.buffer_size)

            # 7. Запись результата в memory_dict
            Simulation_loop_handler.loop_memory_dict['last_calculated_relative_motion'] = (R_avg, T_avg)
            print(f"[MotionExtractor] ✅ Normalized motion written (divided by {self.buffer_size})")

            # 8. Очистка буфера
            self.motion_buffer.clear()
            self.frame_counter = 0

            # 9. Очистка кэша CUDA
            if self.device == 'cuda':
                torch.cuda.empty_cache()

        # ✅ Возвращаем None (результат уже в memory_dict)
        return None