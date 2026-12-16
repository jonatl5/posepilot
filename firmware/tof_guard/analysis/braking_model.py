"""Section 4.3. Constant speed during the delay, then first-order decay."""
import math

DELAY_S = 0.25
LAG_S = 0.45


def estimated_clearance_m(first_mm, speed_m_s):
    """Integrate the exponential velocity tail to rest, retaining signed clearance."""
    if not 0 < first_mm < 8190 or not math.isfinite(speed_m_s) or speed_m_s < 0:
        raise ValueError("invalid trigger range or approach speed")
    return first_mm/1000 - speed_m_s*(DELAY_S+LAG_S)
