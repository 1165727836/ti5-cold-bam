import numpy as np


def aggregate(rows):
    """Equal trial weight, with active/release sharing each lift/drop trial."""
    weight = sum(r['trial_weight'] for r in rows)
    return dict(
        mae_deg=sum(r['trial_weight'] * r['mae_deg'] for r in rows) / weight,
        rmse_deg=np.sqrt(sum(r['trial_weight'] * r['rmse_deg']**2 for r in rows) / weight),
        max_deg=max(r['max_deg'] for r in rows),
        velocity_rmse_rad_s=np.sqrt(sum(r['trial_weight'] * r['velocity_rmse_rad_s']**2 for r in rows) / weight),
    )
