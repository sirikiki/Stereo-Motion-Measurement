"""Select frames on their acquisition clock, with an explicit live fallback."""

MAX_DISPLAY_AGE_S = .50


def update_measurement_cache(previous, packet, now):
    if packet.get('fp_backend_error'):
        return None
    if packet.get('measurement_views') is None:
        return previous
    stamp=packet.get('measurement_ns',0)/1e9
    if previous is not None and stamp<=previous[2]:
        return previous
    detections=packet.get('measurement_detections',[None,None])
    if not any(detections) or not 0<=now-stamp<MAX_DISPLAY_AGE_S:
        return None
    return packet['measurement_views'],detections,stamp


def select_tracking_images(packet, measurement, prefer_measurement, now):
    if (packet.get('tracking_mode')=='fp' and prefer_measurement and measurement
            and 0<=now-measurement[2]<MAX_DISPLAY_AGE_S):
        views,detections,stamp=measurement
        return views,detections,('measurement',stamp)
    return packet['views'],packet['detections'],('live',packet.get('host_read_complete_ns'))
