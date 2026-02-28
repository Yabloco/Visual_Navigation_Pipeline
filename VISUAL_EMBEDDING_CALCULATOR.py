from Default_interfaces import Default_node_interface
import torch
import torch.nn as nn
import torchvision.models as models
from torch.nn.functional import cosine_similarity
# ✅ Импорт из нового модуля torch.amp
from torch.amp import autocast
import csv
import numpy as np


class VISUAL_EMBEDDING_CALCULATOR(Default_node_interface):
    def __init__(self, params=None):
        super().__init__()

        self.first = None
        self.ctr = 0

        # 1. Настройка устройства
        if torch.cuda.is_available():
            self.device = 'cuda'
            torch.backends.cudnn.benchmark = True
            print(f"[EmbeddingCalculator] Using GPU: {torch.cuda.get_device_name(0)}")
        else:
            self.device = 'cpu'
            print("[EmbeddingCalculator] GPU not found, using CPU")

        # 2. Путь к CSV
        self.csv_path = params[0] if params else 'embeddings.csv'
        with open(self.csv_path, 'w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['timestamp', 'embedding_vector'])

        # 3. Загрузка ResNet18
        self.backbone = models.resnet18(weights=models.ResNet18_Weights.IMAGENET1K_V1)
        self.backbone.fc = nn.Identity()  # Убираем FC слой → выход 512-D
        self.backbone = self.backbone.eval().to(self.device)

        # 4. Прогрев модели
        self._warmup()

    def _warmup(self):
        """Прогрев модели для стабильной работы на GPU"""
        dummy_input = torch.zeros(1, 3, 224, 224).to(self.device)
        with torch.no_grad():
            # ✅ ИСПРАВЛЕНО: 'cuda' первым аргументом
            with autocast('cuda', enabled=(self.device == 'cuda')):
                _ = self.backbone(dummy_input)
        print("[EmbeddingCalculator] Model warmed up")

    def forward(self, x):
        """
        x: Tensor (B, C, H, W), нормализованный [0, 1]
        return: Tensor (B, 512), L2-normalized
        """
        # Ресайз до 224x224
        x = torch.nn.functional.interpolate(x, size=(224, 224), mode='bilinear', align_corners=False)

        with torch.no_grad():
            # ✅ ИСПРАВЛЕНО: 'cuda' первым аргументом
            with autocast('cuda', enabled=(self.device == 'cuda')):
                emb = self.backbone(x)  # (B, 512)

        # L2 нормализация
        emb = torch.nn.functional.normalize(emb, p=2, dim=1)
        return emb

    def __call__(self, Simulation_loop_handler):
        if not Simulation_loop_handler.loop_memory_dict.get('Unprocessed_cords_from_TR'):
            return None

        x = Simulation_loop_handler.loop_memory_dict.get('last_gotten_image')
        if x is None:
            return None

        # 1. Предобработка
        if x.ndim == 2:
            x = x[:, :, None]

        x = torch.from_numpy(x.transpose(2, 0, 1)).float().unsqueeze(0)

        if x.max() > 1.0:
            x = x / 255.0

        # Повторение каналов если ЧБ (1 → 3 канала для ResNet)
        if x.shape[1] == 1:
            x = x.repeat(1, 3, 1, 1)

        x = x.to(self.device)

        # 2. Извлечение эмбеддинга
        emb = self.forward(x)

        # 3. Логика сравнения
        self.ctr += 1
        if self.ctr == 3:
            self.first = emb.detach().clone()
        elif self.ctr < 3:
            return None

        sim = None
        if self.first is not None:
            sim = cosine_similarity(emb, self.first, dim=1).item()
            print(f"Loop Similarity: {sim:.4f}")

        # 4. Сохранение в память
        Simulation_loop_handler.loop_memory_dict['last_frame_embedding'] = emb.detach().clone()

        # 5. Запись в CSV
        with open(self.csv_path, 'a', newline='') as file:
            writer = csv.writer(file)
            emb_np = emb.detach().cpu().numpy().flatten().tolist()
            row = [round(Simulation_loop_handler.sim.getSimulationTime(), 2)] + emb_np
            writer.writerow(row)

        Simulation_loop_handler.loop_memory_dict['Unprocessed_cords_from_TR'] = False

        if self.device == 'cuda':
            torch.cuda.empty_cache()


    def __del__(self):
        if self.device == 'cuda':
            torch.cuda.empty_cache()