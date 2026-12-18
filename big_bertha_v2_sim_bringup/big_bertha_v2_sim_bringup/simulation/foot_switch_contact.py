"""Per-contact normal-force projection for simulated foot switches."""

import torch


def switch_press_forces(forces, points, normals, counts, starts, centres, axes, radius, friction=None):
    """Sum compressive normal forces at each switch from PhysX packed contacts.

    Counts/starts are (sensor, filter); centres and unit axes are (sensor, 3).
    Axis points in the direction of force applied to the switch. Friction,
    when supplied, is a separate packed (vectors, points, counts, starts) tuple.
    """
    def accumulate(vectors, locations, pair_counts, pair_starts):
        pair_counts = pair_counts.reshape(-1).to(torch.long)
        pair_starts = pair_starts.reshape(-1).to(torch.long)
        sensor_count = centres.shape[0]
        if pair_counts.numel() % sensor_count:
            raise ValueError("contact pairs must divide evenly across sensors")
        filters = pair_counts.numel() // sensor_count
        pair_ids = torch.repeat_interleave(torch.arange(pair_counts.numel(), device=pair_counts.device), pair_counts)
        first = torch.cumsum(pair_counts, 0) - pair_counts
        indices = pair_starts[pair_ids] + torch.arange(pair_ids.numel(), device=pair_counts.device) - first[pair_ids]
        sensor_ids = torch.div(pair_ids, filters, rounding_mode="floor")
        in_region = torch.linalg.vector_norm(locations[indices] - centres[sensor_ids], dim=-1) <= radius
        component = (vectors[indices] * axes[sensor_ids]).sum(dim=-1)
        result = centres.new_zeros(sensor_count)
        result.scatter_add_(0, sensor_ids, torch.where(in_region, component, 0.0))
        return result

    result = accumulate(forces.reshape(-1, 1) * normals, points, counts, starts)
    if friction is not None:
        result += accumulate(*friction)
    return result.clamp_min(0.0)
