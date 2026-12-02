"""Read-only offline-trained supervised drift predictor. Does not command thrusters."""
import json,math
from pathlib import Path
from train_ai_shadow_v062 import features, predict

class ShadowPredictor:
    def __init__(self, path=None):
        path=Path(path) if path else Path(__file__).resolve().parent/'ai_shadow_model_v062.json'
        self.model=json.loads(path.read_text(encoding='utf-8'))
        assert self.model['schema']=='sadong_rov_ai_shadow_v062'
        assert len(self.model['weights'])==len(self.model['feature_names'])+1
        self.horizon=self.model['horizon_s']

    def predict(self, row):
        values=features(row)
        if not all(math.isfinite(v) for v in values):return None
        # Safety: shadow output never touches control; clipping display-only to avoid misleading extreme forecasts.
        return max(-10.,min(10.,predict(self.model,values)))
