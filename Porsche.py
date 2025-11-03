"""
porsche_engine_sim.py

Simplified, self-contained Python simulation of an internal combustion engine
with subsystems: Cylinder, Piston, Crankshaft, Turbocharger, FuelInjector,
ECU (control logic), CoolingSystem, OilSystem, and Transmission.

Run as a script to see a short demo simulation.
"""

import math
import random
import time

# ---------- Basic constants ----------
AIR_DENSITY = 1.225  # kg/m^3 at sea level
G = 9.80665  # m/s^2

# ---------- Low-level components ----------


class Cylinder:
    """Represents a single cylinder and basic thermodynamic response."""

    def __init__(self, displacement_m3, compression_ratio, bore_m=None, stroke_m=None):
        self.displacement = displacement_m3  # m^3 per cylinder
        self.compression_ratio = compression_ratio
        self.intake_temp = 300.0  # K
        self.exhaust_temp = 800.0  # K (initial)
        self.charge_mass = 0.0  # kg of air + fuel
        self.fuel_energy_density = 44e6  # J/kg (gasoline)
        self.thermal_efficiency = 0.32  # baseline brake thermal efficiency

    def combust(self, fuel_mass_kg, air_mass_kg):
        """
        Simulate combustion for a single power stroke.
        Returns produced energy (J), leftover heat (J), and exhaust temp (K).
        """
        if fuel_mass_kg <= 0 or air_mass_kg <= 0:
            return 0.0, 0.0, self.exhaust_temp
        fuel_energy = fuel_mass_kg * self.fuel_energy_density
        # Effective mechanical energy = fuel_energy * thermal_efficiency (simplified)
        mech_energy = fuel_energy * self.thermal_efficiency
        heat_loss = fuel_energy - mech_energy
        # Estimate exhaust temp (very rough)
        # heat to exhaust ~ heat_loss, assume exhaust mass = air_mass + fuel_mass
        exhaust_mass = air_mass_kg + fuel_mass_kg
        # J/(kg*K) effective high-temp mixture cp (very rough)
        specific_heat = 1100.0
        delta_t = heat_loss / (exhaust_mass * specific_heat + 1e-9)
        new_exhaust_temp = min(2000.0, self.intake_temp + delta_t)
        self.exhaust_temp = new_exhaust_temp
        return mech_energy, heat_loss, self.exhaust_temp


class Crankshaft:
    """Converts cylinder impulses into rotational speed and torque, with inertia."""

    def __init__(self, inertia_kgm2=0.25):  # typical small sports engine flywheel inertia
        self.inertia = inertia_kgm2
        self.angular_velocity = 0.0  # rad/s
        self.torque = 0.0  # Nm

    @property
    def rpm(self):
        return max(0.0, self.angular_velocity * 60.0 / (2.0 * math.pi))

    def apply_torque(self, torque_nm, dt):
        """
        Update angular velocity given applied torque and time step dt.
        torque_nm: net torque applied to crank (Nm)
        dt: seconds
        """
        # angular acceleration = torque / inertia
        alpha = torque_nm / (self.inertia + 1e-9)
        self.angular_velocity += alpha * dt
        # simplified frictional damping
        damping = 0.02
        self.angular_velocity *= max(0.0, 1.0 - damping * dt)


class Turbocharger:
    """Simple turbo model: boost pressure as function of exhaust energy and rpm, with lag."""

    def __init__(self, max_boost_bar=1.5):
        self.boost_bar = 0.0  # gauge pressure in bar
        self.spool_rpm = 0.0
        self.lag = 0.15  # seconds typical transient spool lag
        self.max_boost_bar = max_boost_bar

    def update(self, exhaust_energy_j, crank_rpm, dt):
        """
        exhaust_energy_j: rough measure of energy available in exhaust per time step
        crank_rpm: engine rpm
        """
        # spool speed driven by exhaust energy and rpm
        drive = (exhaust_energy_j * 1e-3) + (crank_rpm / 1000.0)
        target_spool = min(200000.0, drive * 1000.0)
        # simple first-order lag
        spool_change = (target_spool - self.spool_rpm) * \
            (dt / (self.lag + 1e-9))
        self.spool_rpm += spool_change
        # boost approx scales with spool_rpm
        self.boost_bar = min(self.max_boost_bar,
                             (self.spool_rpm / 200000.0) * self.max_boost_bar)


class FuelInjector:
    """Controls fuel flow given injector pulse width and pressure (simplified)."""

    def __init__(self, max_flow_kg_s=0.1):
        self.max_flow = max_flow_kg_s

    def fuel_mass_per_cycle(self, pulse_width_s, cycles_per_s):
        # pulse_width_s is fraction of cycle or absolute seconds; assume seconds
        if cycles_per_s <= 0 or pulse_width_s <= 0:
            return 0.0
        # fuel flow in kg/s limited by max_flow
        flow = min(self.max_flow, (pulse_width_s * self.max_flow))
        # fuel per second * (1 / cycles_per_s) * (1 sec) ??? We'll compute per cycle:
        # fuel_per_sec = flow; fuel_per_cycle = flow / cycles_per_s
        fuel_per_cycle = flow / cycles_per_s
        return fuel_per_cycle


class CoolingSystem:
    """Models engine coolant temperature dynamics."""

    def __init__(self, ambient_temp_c=25.0, capacity_j_per_k=80000.0):
        self.ambient_temp = ambient_temp_c + 273.15
        self.coolant_temp = self.ambient_temp
        self.heat_capacity = capacity_j_per_k
        self.flow_rate = 0.5  # relative pump strength

    def absorb_heat(self, heat_j, dt):
        # heat_j added increases coolant temp
        dT = heat_j / (self.heat_capacity + 1e-9)
        self.coolant_temp += dT
        # cooling to ambient proportional to flow_rate and difference
        cooling = (self.coolant_temp - self.ambient_temp) * \
            0.1 * self.flow_rate * dt
        self.coolant_temp -= cooling


class OilSystem:
    """Tracks oil temp and simple lubrication health."""

    def __init__(self):
        self.oil_temp = 350.0  # K
        self.degradation = 0.0  # 0..1

    def apply_wear(self, temp_k, dt):
        # increases degradation if hot
        if temp_k > 360:
            self.degradation += (temp_k - 360) * 1e-5 * dt
        self.oil_temp = temp_k

# ---------- High-level controller (ECU) ----------


class ECU:
    """
    Simplified Engine Control Unit.
    - decides injector pulse width (fuel)
    - controls ignition timing (not modelled in detail)
    - controls target idle speed, rev limits
    - open-loop and simple closed-loop boost control
    """

    def __init__(self, engine):
        self.engine = engine
        self.idle_rpm = 900.0
        self.redline_rpm = 7000.0
        self.lean_lambda = 1.05  # target air-fuel lambda (slightly lean)
        self.foot_throttle = 0.0  # 0..1
        self.boost_target_bar = 0.5
        self.wastegate_open = False

    def compute_fuel_per_cycle(self, air_mass_per_cycle):
        """
        Compute fuel mass (kg) per cycle from target lambda.
        Stoichiometric air-fuel ratio for gasoline ~14.7 by mass.
        So fuel_mass = air_mass / AFR.
        Adjust for lambda.
        """
        afr_stoich = 14.7
        target_afr = afr_stoich * self.lean_lambda
        fuel_mass = air_mass_per_cycle / target_afr
        # Scale with throttle (foot throttle 0..1)
        fuel_mass *= max(0.01, self.foot_throttle)
        return fuel_mass

    def update(self, dt):
        """High-level control each timestep: can adjust throttle/boost etc."""
        # simple boost control: increase boost_target when throttle > 0.25
        if self.foot_throttle > 0.25:
            self.boost_target_bar = min(
                self.engine.turbo.max_boost_bar, 0.5 + 1.0 * self.foot_throttle)
        else:
            self.boost_target_bar = 0.05

        # Wastegate decision: if current boost > target, open wastegate
        self.wastegate_open = self.engine.turbo.boost_bar > self.boost_target_bar

        # rev limiter / torque cut if rpm > redline
        if self.engine.crank.rpm > self.redline_rpm:
            # cut throttle
            self.foot_throttle *= 0.6

# ---------- Engine assembly ----------


class Engine:
    """Top-level engine that ties subsystems together."""

    def __init__(self, num_cylinders=6, total_displacement_l=3.0, compression_ratio=10.5):
        self.num_cylinders = num_cylinders
        displacement_m3 = (total_displacement_l / 1000.0)  # liters -> m^3
        # per-cylinder displacement
        self.cylinder = Cylinder(
            displacement_m3 / num_cylinders, compression_ratio)
        self.crank = Crankshaft(inertia_kgm2=0.35)
        self.turbo = Turbocharger(max_boost_bar=1.6)
        # total capacity scaled by cylinders
        self.injector = FuelInjector(max_flow_kg_s=0.08 * num_cylinders)
        self.cooling = CoolingSystem()
        self.oil = OilSystem()
        self.ecu = ECU(self)
        # geometry / performance multipliers
        # fraction of power lost to friction/drivetrain in engine block
        self.mechanical_losses = 0.15
        self.gas_exchange_efficiency = 0.9  # volumetric efficiency baseline
        self.intake_restriction = 0.01  # m^2 rough intake area effect
        self.fuel_consumption_total = 0.0  # kg
        self.time = 0.0

    def ambient_conditions(self):
        return {'air_density': AIR_DENSITY}

    def compute_air_mass_per_cycle(self, rpm, boost_bar):
        """
        Estimate mass of air entering each cylinder per cycle (kg).
        Very simplified: mass = density * volume * VE * (1 + boost)
        """
        # cycles per second per cylinder: rpm/60 / (2 for 4-stroke -> intake every 2 revs)
        cycles_per_s = (rpm / 60.0) / 2.0
        # volumetric efficiency might increase with boost and rpm; keep simple relation:
        ve = self.gas_exchange_efficiency * (1.0 + 0.6 * boost_bar)
        volume = self.cylinder.displacement  # m3
        # rough density boost effect
        rho = AIR_DENSITY * (1.0 + 0.2 * boost_bar)
        air_mass_per_cycle = rho * volume * ve
        return max(1e-6, air_mass_per_cycle), cycles_per_s

    def step(self, dt):
        """Advance simulation by dt seconds."""
        self.time += dt
        # ECU decides throttle and boost targets
        self.ecu.update(dt)
        rpm = self.crank.rpm
        boost = self.turbo.boost_bar

        # compute air mass per cylinder per cycle
        air_mass_per_cycle, cycles_per_s = self.compute_air_mass_per_cycle(
            rpm if rpm > 100.0 else 100.0, boost)

        # ECU computes fuel per cycle
        fuel_per_cycle = self.ecu.compute_fuel_per_cycle(air_mass_per_cycle)

        # injector actual fuel per cycle limited
        fuel_per_cycle = min(fuel_per_cycle, self.injector.fuel_mass_per_cycle(
            0.005 * self.ecu.foot_throttle + 0.001, max(cycles_per_s, 1e-6)))

        # combustion energy per cylinder per cycle
        mech_energy_per_cycle, heat_loss, exhaust_temp = self.cylinder.combust(
            fuel_per_cycle, air_mass_per_cycle)
        # total mechanical power from all cylinders (J per cycle * cycles per second * num cylinders)
        mech_power_w = mech_energy_per_cycle * cycles_per_s * self.num_cylinders

        # mechanical torque at crank: power = torque * angular_velocity
        omega = max(1e-6, self.crank.angular_velocity)
        torque_from_combustion = mech_power_w / \
            omega if omega > 1e-9 else mech_power_w / \
            (2.0 * math.pi / 60.0)  # fallback

        # apply mechanical loss
        torque_after_losses = torque_from_combustion * \
            (1.0 - self.mechanical_losses)

        # add pumping losses / friction torque based on rpm
        friction_torque = 0.02 * rpm  # simplistic friction rising with rpm
        net_torque = torque_after_losses - friction_torque

        # update crank rotation
        self.crank.apply_torque(net_torque, dt)

        # turbo update: use exhaust heat_loss as energy input (simplified)
        total_exhaust_energy = heat_loss * cycles_per_s * self.num_cylinders * dt
        self.turbo.update(total_exhaust_energy, rpm, dt)

        # cooling absorbs heat_loss * fraction
        coolant_absorb = heat_loss * cycles_per_s * self.num_cylinders * 0.6 * dt
        self.cooling.absorb_heat(coolant_absorb, dt)

        # oil system reacts to temps
        self.oil.apply_wear(self.cooling.coolant_temp, dt)

        # fuel consumption tracking
        fuel_this_dt = fuel_per_cycle * cycles_per_s * self.num_cylinders * dt
        self.fuel_consumption_total += fuel_this_dt

        # finally, optionally limit rpm by redline
        if self.crank.rpm > self.ecu.redline_rpm:
            # automatic torque cut simulated by reducing torque
            self.crank.apply_torque(-0.5 * torque_after_losses, dt)

        # return telemetry
        power_kw = mech_power_w / 1000.0
        torque_nm = net_torque
        return {
            'time': self.time,
            'rpm': self.crank.rpm,
            'torque_nm': torque_nm,
            'power_kw': power_kw,
            'boost_bar': self.turbo.boost_bar,
            'coolant_temp_k': self.cooling.coolant_temp,
            'oil_temp_k': self.oil.oil_temp,
            'fuel_flow_kg_s': fuel_this_dt / (dt + 1e-12)
        }

# ---------- Transmission (very basic) ----------


class Transmission:
    """Simple gearbox to convert engine RPM to wheel torque/speed."""

    def __init__(self, gear_ratios=None, final_drive=3.4, efficiency=0.92):
        if gear_ratios is None:
            gear_ratios = [3.6, 2.1, 1.5, 1.0, 0.85, 0.7]  # 6-speed example
        self.gear_ratios = gear_ratios
        self.final_drive = final_drive
        self.efficiency = efficiency
        self.gear = 1

    def wheel_torque(self, engine_torque_nm):
        gr = self.gear_ratios[self.gear - 1]
        return engine_torque_nm * gr * self.final_drive * self.efficiency

    def shift_up(self):
        if self.gear < len(self.gear_ratios):
            self.gear += 1

    def shift_down(self):
        if self.gear > 1:
            self.gear -= 1

# ---------- Demo / usage ----------


def run_demo(sim_time=6.0, dt=0.05):
    engine = Engine(num_cylinders=6, total_displacement_l=3.0,
                    compression_ratio=10.5)
    trans = Transmission()
    # start with some crank speed (kick-start)
    engine.crank.angular_velocity = 100.0 * (2 * math.pi / 60.0)  # ~100 rpm
    engine.ecu.foot_throttle = 0.0

    log = []

    t = 0.0
    while t < sim_time:
        # simple scripted driver: warm-up, then throttle up
        if t < 1.0:
            engine.ecu.foot_throttle = 0.05  # idle
        elif t < 2.0:
            engine.ecu.foot_throttle = 0.3
        elif t < 3.5:
            engine.ecu.foot_throttle = 0.7
        else:
            engine.ecu.foot_throttle = 1.0

        telemetry = engine.step(dt)
        # basic shift logic
        if engine.crank.rpm > 2500 and trans.gear < 6:
            trans.shift_up()
        if engine.crank.rpm < 1200 and trans.gear > 1:
            trans.shift_down()

        wheel_torque = trans.wheel_torque(telemetry['torque_nm'])
        telemetry.update({'gear': trans.gear, 'wheel_torque_nm': wheel_torque})
        log.append(telemetry)

        # print a concise status line
        print(f"t={telemetry['time']:.2f}s | RPM={telemetry['rpm']:.0f} | P={telemetry['power_kw']:.2f}kW | "
              f"Tq={telemetry['torque_nm']:.1f}Nm | Boost={telemetry['boost_bar']:.2f}bar | "
              f"Cool={telemetry['coolant_temp_k']-273.15:.1f}C | FuelFlow={telemetry['fuel_flow_kg_s']*3600:.2f}kg/h | Gear={telemetry['gear']}")
        # slow down for readable demo
        time.sleep(0.02)
        t += dt

    # summary
    total_fuel = engine.fuel_consumption_total
    print("\nSimulation complete.")
    print(
        f"Total fuel consumed: {total_fuel:.4f} kg (~{total_fuel*1e3:.1f} g)")
    return log


if __name__ == "__main__":
    run_demo()
