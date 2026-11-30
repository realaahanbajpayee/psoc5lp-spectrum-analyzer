"""Pure UI state policy: local draft is never treated as active device data."""
def configuration_view(draft, applied, telemetry_key, fresh, pending, phase):
    confirmed=bool(fresh and applied is not None and applied[:2]==telemetry_key)
    dirty=draft!=applied
    if pending is not None or phase in ('TIMEOUT','REJECTED','ACK MISMATCH'):
        status=phase
    elif dirty:
        status='DRAFT NOT APPLIED'
    elif not confirmed:
        status='APPLIED ACK / waiting for fresh frame'
    else:
        status='APPLIED • matching live telemetry'
    return confirmed,dirty,status
