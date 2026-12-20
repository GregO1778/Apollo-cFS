"""Transport reviewed AS-512 reconstruction errors to the navigation frame.

This is the source contribution only. Earth model, epoch, IU-to-COM offset,
transcription, sampling and model allowances remain separate requirements.
"""
import math
from as512_trajectory_uncertainty import at
from reference_uncertainty import multiply, rotating_to_inertial
from saturn_reference_frames import SaturnReferenceFrames, finite


def in_navigation_frame(range_seconds, frames):
    if not isinstance(frames, SaturnReferenceFrames):
        raise ValueError('Explicit SaturnReferenceFrames configuration required')
    t = finite(range_seconds, 'range time')
    source = at(t)
    if source['frame'] != 'PACSS10':
        raise ValueError('Expected reviewed PACSS10 source errors')
    angle = frames.rate * (t - frames.grr)
    if not math.isfinite(angle):
        raise ValueError('Earth rotation angle overflow')
    c, s = math.cos(angle), math.sin(angle)
    earth_rotation = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    basis = frames.basis
    transpose = [list(row) for row in zip(*basis)]
    rotation = multiply(multiply(basis, earth_rotation), transpose)
    omega = [row[2] * frames.rate for row in basis]
    record = source['record']
    result = rotating_to_inertial([record['position_component_m']] * 3,
                                  [record['velocity_component_m_s']] * 3,
                                  rotation, omega)
    return dict(range_seconds=t, frame='PACSS13', reference_point='IU',
                source=source, reconstruction_bounds=result,
                frame_provenance=frames.provenance,
                simulation_acceptance_budget=False,
                exclusions=['Earth model and frame uncertainty', 'Epoch uncertainty',
                            'IU-to-COM lever arm', 'Transcription and sampling',
                            'Numerical and vehicle model error'])
