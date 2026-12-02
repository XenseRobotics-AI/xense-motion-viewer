"""RoboGuard reference and command stages shared by the station adapters."""


def guarded_step(guard, inputs, period, plan_reference, advance):
    """Capture the old references, project the new ones, then certify the host's advance."""
    context = guard.begin_tick(inputs, period)
    if context.hold or not plan_reference(inputs):
        return context, None, None
    projected = guard.project_reference(context, inputs)
    candidate = advance(projected.reference)
    certified = guard.certify_step(context, inputs, candidate)
    return context, projected, certified
