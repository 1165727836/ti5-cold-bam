"""One-output-joint model. No CAN imports or hardware operations.

Visuals are schematic. Explicit inertial properties, not visual geometry,
set the 1-DOF dynamics. Defaults are uncalibrated construction seeds.
"""
from dataclasses import dataclass, asdict
import json
import math
from pathlib import Path
import mujoco


@dataclass(frozen=True)
class Parameters:
    arm_mass_kg: float = 6.3
    arm_com_radius_m: float = 0.25
    arm_pivot_inertia_kg_m2: float = 0.525
    drive_reflected_inertia_kg_m2: float = 0.0
    payload_radius_m: float = 0.50
    payload_centroid_inertia_per_kg_m2: float = 0.0041625
    gravity_zero_offset_rad: float = 0.0
    coulomb_friction_Nm: float = 0.0
    viscous_friction_Nm_s_rad: float = 0.0
    current_to_torque_Nm_A: float = 17.675
    current_offset_A: float = 0.0
    gravity_m_s2: float = 9.81
    timestep_s: float = 0.001

    def validate(self):
        for key, value in asdict(self).items():
            if not math.isfinite(value):
                raise ValueError(f'{key} must be finite')
            if key not in ('gravity_zero_offset_rad', 'current_offset_A') and value < 0:
                raise ValueError(f'{key} must be nonnegative')
        if min(self.arm_mass_kg, self.arm_com_radius_m, self.payload_radius_m,
               self.current_to_torque_Nm_A, self.gravity_m_s2, self.timestep_s) <= 0:
            raise ValueError('Mass, radii, gain, gravity and timestep must be positive')
        if self.arm_pivot_inertia_kg_m2 <= self.arm_mass_kg*self.arm_com_radius_m**2:
            raise ValueError('Arm pivot inertia must exceed m*r_com^2')
        return self


def load_parameters(path):
    return Parameters(**json.loads(Path(path).read_text())['parameters']).validate()


def properties(p, payload_kg):
    p.validate()
    if not math.isfinite(payload_kg) or payload_kg < 0:
        raise ValueError('Invalid payload')
    mass = p.arm_mass_kg + payload_kg
    moment = p.arm_mass_kg*p.arm_com_radius_m + payload_kg*p.payload_radius_m
    com = moment/mass
    inertia = (p.arm_pivot_inertia_kg_m2 + payload_kg*p.payload_radius_m**2
               + payload_kg*p.payload_centroid_inertia_per_kg_m2)
    return dict(payload_mass_kg=payload_kg, moving_mass_kg=mass,
                combined_com_radius_m=com, gravity_amplitude_Nm=p.gravity_m_s2*moment,
                rigid_pivot_inertia_kg_m2=inertia,
                total_joint_inertia_kg_m2=inertia+p.drive_reflected_inertia_kg_m2,
                combined_com_inertia_kg_m2=inertia-mass*com**2)


def model_xml(p, payload_kg):
    v=properties(p,payload_kg)
    ic=v['combined_com_inertia_kg_m2']
    # Positive inertia completion on locked axes, not a reconstruction of the plate.
    # Only the y moment enters this fixed-base, one-hinge model.
    iz=min(0.001,ic)
    quat=f'{math.cos(p.gravity_zero_offset_rad/2):.17g} 0 {math.sin(p.gravity_zero_offset_rad/2):.17g} 0'
    # Plate vertices and payload display dimensions are illustrative, not measured.
    vertices=[]
    for y in (-0.008,0.008):
        for x,z in ((-.09,.03),(.09,.03),(.035,-p.payload_radius_m),(-.035,-p.payload_radius_m)):
            vertices.extend((x,y,z))
    mesh=' '.join(map(str,vertices))
    payload_visual=''
    if payload_kg:
        payload_visual=f'<geom name="payload_visual" type="cylinder" pos="0 -0.04 {-p.payload_radius_m}" quat="0.7071067811865476 0.7071067811865476 0 0" size="0.09 {0.012*payload_kg/3}" rgba="0.7 0.72 0.75 1"/>'
    return f'''<mujoco model="ti5_pendulum_payload_{payload_kg:g}kg">
  <compiler angle="radian" inertiafromgeom="false"/>
  <option timestep="{p.timestep_s}" gravity="0 0 {-p.gravity_m_s2}" integrator="implicitfast">
    <flag contact="disable"/>
  </option>
  <visual>
    <headlight ambient="0.4 0.4 0.4" diffuse="0.7 0.7 0.7" specular="0.15 0.15 0.15"/>
    <rgba haze="0.86 0.90 0.95 1"/>
  </visual>
  <default><geom contype="0" conaffinity="0" density="0"/></default>
  <asset>
    <texture name="bright_background" type="skybox" builtin="gradient" rgb1="0.92 0.95 0.98" rgb2="0.72 0.79 0.88" width="256" height="1536"/>
    <mesh name="schematic_plate" vertex="{mesh}"/>
  </asset>
  <worldbody>
    <light pos="1 -2 3" ambient="0.12 0.12 0.12" diffuse="0.7 0.7 0.7" specular="0.2 0.2 0.2"/>
    <geom name="fixed_motor_visual" type="cylinder" pos="0 0.10 0.8" quat="0.7071067811865476 0.7071067811865476 0 0" size="0.105 0.08" rgba="0.6 0.62 0.65 1"/>
    <body name="moving_assembly" pos="0 0 0.8" quat="{quat}">
      <joint name="output_joint" type="hinge" axis="0 1 0" limited="false"
             armature="{p.drive_reflected_inertia_kg_m2}" damping="{p.viscous_friction_Nm_s_rad}" frictionloss="{p.coulomb_friction_Nm}"/>
      <inertial pos="0 0 {-v['combined_com_radius_m']}" mass="{v['moving_mass_kg']}" diaginertia="{ic} {ic} {iz}"/>
      <geom name="arm_visual" type="mesh" mesh="schematic_plate" rgba="0.12 0.14 0.16 1"/>
      {payload_visual}
      <site name="arm_tip" pos="0 0 {-p.payload_radius_m}" size="0.008"/>
    </body>
  </worldbody>
  <actuator><motor name="output_torque" joint="output_joint" gear="1" ctrllimited="false" forcelimited="false"/></actuator>
</mujoco>
'''


def build_model(p, payload_kg):
    return mujoco.MjModel.from_xml_string(model_xml(p,payload_kg))


def current_to_torque(current_A, p):
    """Nominal joint torque conversion; no second gear-ratio multiplication."""
    return p.current_to_torque_Nm_A*(current_A-p.current_offset_A)
