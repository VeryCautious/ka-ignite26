"""Handkippen: Kippwinkel eines von Hand gekippten RPLIDAR C1 je Umdrehung aus den Scandaten (nur numpy).

    estimator.py  HandTiltEstimator - Startphase (waagrecht, still) -> Raummodell -> Winkel je Umdrehung
    sim.py        HandMotion (menschliche Kippbewegung) + HandSim (Sim-Welt + C1Model, Wahrheit getrennt)

Benutzt von der Quelle fleet/sources/hand3d.py und test_hand3d.py; Anleitung HAND3D.md.
"""
from fleet.handtilt.estimator import HandTiltEstimator, RoomModel, run_offline   # noqa: F401
