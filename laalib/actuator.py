"""Section 1: modular linear actuator - parametric geometry and performance (analytical; component data typical,
ASSUMED where marked).

Layout along the actuator axis (local x, rear pivot at x = 0):
  rear clevis (pin at 0) | NEMA 17 with integrated T8 lead screw (body 34 mm) | motor plate + F8-16M thrust bearing |
  printed housing (keyed slot = anti-rotation guide, limit switches at both ends) | front cap with 12 mm bronze bushing |
  12 x 1 mm aluminium extension tube driven by the nut carrier | front clevis (rod end).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

G = 9.81

X_CLEVIS = 8.0           # rear pin -> motor back face
L_MOTOR = 34.0           # NEMA 17 body (34 mm, ~0.28 N m holding, integrated T8 screw)
L_PLATE = 6.0            # motor plate incl. thrust-bearing seat
L_CARRIER = 24.0         # nut carrier length (nut flange recess + 8 mm tube socket)
L_CAP = 10.0             # front cap with bushing
TUBE_OUT = 9.0           # tube protrusion beyond the cap when retracted (rod-end socket clears the cap)
X_ROD_PIN = 8.0          # tube end -> front pin
HOUSING_SPARE = 5.0      # clearance at both ends of the nut travel (limit-switch trip zone)


@dataclass(frozen=True)
class Screw:
    name: str
    d: float           # nominal mm
    lead: float        # mm per rev
    d_root: float      # mm
    mu: float = 0.20   # brass nut on steel, lightly greased (ASSUMED)
    flank_deg: float = 15.0   # trapezoidal 30 deg thread: half-angle 15

    @property
    def efficiency(self):
        """Raising efficiency of a trapezoidal screw: tan(lambda) / tan(lambda + phi'),  phi' = atan(mu / cos(flank))."""
        lam = math.atan(self.lead / (math.pi * (self.d - self.lead / 2)))
        phi = math.atan(self.mu / math.cos(math.radians(self.flank_deg)))
        return math.tan(lam) / math.tan(lam + phi)

    @property
    def self_locking(self):
        lam = math.atan(self.lead / (math.pi * (self.d - self.lead / 2)))
        return math.tan(lam) < self.mu / math.cos(math.radians(self.flank_deg))


SCREWS = {"T8 x 1": Screw("T8 x 1", 8, 1.0, 6.5), "T8 x 2 (selected)": Screw("T8 x 2 (selected)", 8, 2.0, 6.2),
          "T8 x 4 (2-start)": Screw("T8 x 4 (2-start)", 8, 4.0, 6.2), "T8 x 8 (4-start)": Screw("T8 x 8 (4-start)", 8, 8.0, 6.2)}
SELECTED = SCREWS["T8 x 2 (selected)"]


@dataclass(frozen=True)
class Motor:
    name: str = "NEMA 17 34 mm, integrated T8 screw"
    T_hold: float = 0.28      # N m (ASSUMED typical)
    I_phase: float = 1.0      # A (set by driver Vref)
    R_phase: float = 2.8      # ohm
    rpm_full: float = 300.0   # rpm where torque is still ~70 % of holding at 12 V, 1/8 microstep (ASSUMED)
    steps: int = 200

    def torque_at(self, rpm):
        """Pull-out torque estimate: flat to ~150 rpm, then falling (typical 12 V curve, ASSUMED)."""
        if rpm <= 150:
            return 0.80 * self.T_hold
        return max(0.0, 0.80 * self.T_hold * (1 - 0.55 * (rpm - 150) / 450))


MOTOR = Motor()


@dataclass(frozen=True)
class Actuator:
    stroke: float = 80.0
    screw: Screw = SELECTED
    motor: Motor = MOTOR
    sf: float = 2.0                 # design safety factor on motor torque (missed steps are not acceptable)
    microstep: int = 8

    @property
    def L_housing(self):
        return self.stroke + L_CARRIER + 2 * HOUSING_SPARE

    @property
    def L_retracted(self):
        """Pin-to-pin length, retracted."""
        x_cap = X_CLEVIS + L_MOTOR + L_PLATE + self.L_housing
        return x_cap + L_CAP + TUBE_OUT + X_ROD_PIN

    @property
    def L_extended(self):
        return self.L_retracted + self.stroke

    @property
    def tube_length(self):
        return self.stroke + L_CAP + TUBE_OUT + L_CARRIER / 2 + 5.0

    @property
    def screw_length(self):
        return L_PLATE + self.L_housing - 2.0

    @property
    def mech_advantage(self):
        """Force per unit torque (N / N m) = 2 pi eta / lead (lead in m)."""
        return 2 * math.pi * self.screw.efficiency / (self.screw.lead / 1000)

    def force(self, rpm=120.0):
        """Continuous push / pull force (N) at a screw speed, with the safety factor."""
        return self.motor.torque_at(rpm) / self.sf * self.mech_advantage

    def speed(self, rpm=120.0):
        return rpm / 60 * self.screw.lead            # mm/s

    def torque_for(self, F):
        return F / self.mech_advantage              # N m at the motor

    def buckling(self):
        """Euler buckling (N) of (a) the lead screw between thrust bearing and nut at full extension (fixed-free in
        the worst case, K = 2), (b) the extension tube (pinned-pinned, K = 1, guided in the bushing)."""
        E_s, E_al = 200e3, 69e3
        I_s = math.pi * self.screw.d_root ** 4 / 64
        L_s = L_PLATE + self.L_housing
        P_s = math.pi ** 2 * E_s * I_s / (2.0 * L_s) ** 2
        I_t = math.pi * (12 ** 4 - 10 ** 4) / 64
        L_t = self.tube_length
        P_t = math.pi ** 2 * E_al * I_t / (1.0 * L_t) ** 2
        return dict(screw_N=P_s, tube_N=P_t, governing_N=min(P_s, P_t))

    def current(self, holding=False):
        """Stepper current drawn from a 12 V supply (approx.): copper loss / supply V / chopper efficiency."""
        P = 2 * self.motor.I_phase ** 2 * self.motor.R_phase * (0.7 if holding else 1.0)
        return P / 12.0 / 0.85

    def safe_load(self, rpm=120.0):
        """Safe operating axial load (N): min(motor-limited force, nut PV / bearing limits, buckling / 4)."""
        nut_limit = 250.0                            # brass T8 nut, conservative continuous load (ASSUMED)
        thrust_limit = 400.0                         # F8-16M static capacity >> this; PLA housing pull-out governs (ASSUMED)
        return min(self.force(rpm), nut_limit, thrust_limit, self.buckling()["governing_N"] / 4)

    def table(self, rpm=120.0):
        b = self.buckling()
        return dict(stroke_mm=self.stroke, retracted_mm=round(self.L_retracted, 1), extended_mm=round(self.L_extended, 1),
                    housing_mm=round(self.L_housing, 1), speed_mm_s=round(self.speed(rpm), 1), force_N=round(self.force(rpm), 1),
                    torque_needed_Nm_at_100N=round(self.torque_for(100.0), 4), mech_advantage_N_per_Nm=round(self.mech_advantage, 0),
                    efficiency=round(self.screw.efficiency, 3), self_locking=self.screw.self_locking, buckling_screw_N=round(b["screw_N"]),
                    buckling_tube_N=round(b["tube_N"]), current_A_moving=round(self.current(), 2), current_A_holding=round(self.current(True), 2),
                    safe_load_N=round(self.safe_load(rpm), 1), resolution_um=round(self.screw.lead / (self.motor.steps * self.microstep) * 1000, 2))


VARIANTS = {"LA-50": Actuator(50.0), "LA-80": Actuator(80.0), "LA-120": Actuator(120.0)}
