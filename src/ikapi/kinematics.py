import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from src.config.config import IkConfig
from ikpy.chain import Chain
import logging
logger = logging.getLogger(__name__)
ikconfig = IkConfig()

# 腰部关节：在臂部 IK/FK 中固定为指定值，不作为优化变量
WAIST_JOINT_NAMES = ("idx01_waist_lift_joint", "idx02_waist_pitch_joint")

def _clone(element):
    return ET.fromstring(ET.tostring(element, encoding="unicode"))


def _xml_child(element, name):
    for item in element:
        if item.tag == name:
            return item
    return None


def _joint_child_link(joint):
    child = _xml_child(joint, "child")
    if child is None:
        return None
    return child.get("link")


def _parse_urdf(urdf_path):
    root = ET.parse(urdf_path).getroot()
    links = {}
    joints = {}

    for link in root.findall("link"):
        name = link.get("name")
        if name:
            links[name] = link

    for joint in root.findall("joint"):
        name = joint.get("name")
        if name:
            joints[name] = joint

    return links, joints


def _chain_links(joints_by_name, joint_names, base_link):
    names = [base_link]
    for joint_name in joint_names:
        child_link = _joint_child_link(joints_by_name[joint_name])
        if child_link is None:
            raise ValueError(f"Joint {joint_name} has no child link")
        names.append(child_link)
    return names


def _write_chain_urdf(source_urdf_path, temp_dir, file_name, joint_names, base_link="base_link"):
    links_by_name, joints_by_name = _parse_urdf(source_urdf_path)
    link_names = _chain_links(joints_by_name, joint_names, base_link)

    robot = ET.Element("robot", {"name": file_name.removesuffix(".urdf")})
    for link_name in link_names:
        if link_name not in links_by_name:
            raise ValueError(f"Link {link_name} not found in {source_urdf_path}")
        robot.append(_clone(links_by_name[link_name]))

    for joint_name in joint_names:
        if joint_name not in joints_by_name:
            raise ValueError(f"Joint {joint_name} not found in {source_urdf_path}")
        robot.append(_clone(joints_by_name[joint_name]))

    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")
    path = Path(temp_dir) / file_name
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path


def _joint_limits(urdf_path, joint_names):
    _, joints_by_name = _parse_urdf(urdf_path)
    limits = {}

    for name in joint_names:
        joint = joints_by_name.get(name)
        if joint is None:
            continue
        limit = _xml_child(joint, "limit")
        if limit is None:
            limits[name] = (None, None)
            continue
        lower = limit.get("lower")
        upper = limit.get("upper")
        limits[name] = (
            float(lower) if lower is not None else None,
            float(upper) if upper is not None else None,
        )

    return limits


def _as_joint_dict(values, joint_names):
    if values is None:
        return {}
    if isinstance(values, dict):
        return dict(values)
    if len(values) != len(joint_names):
        raise ValueError(f"Expected {len(joint_names)} joint values, got {len(values)}")
    return dict(zip(joint_names, values))


def _active_mask(chain_joint_names, active_joint_names):
    active = set(active_joint_names)
    return [False] + [name in active for name in chain_joint_names]


def _as_pose_matrix(pose_matrix):
    matrix = np.array(pose_matrix, dtype=float)
    if matrix.shape != (4, 4):
        raise ValueError(f"Expected a 4x4 pose matrix, got shape {matrix.shape}")
    return matrix


class A2DKinematics:
    def __init__(self, urdf_path=ikconfig.urdf_path):
        self.urdf_path = urdf_path
        if not self.urdf_path.exists():
            logger.error(f"URDF not found: {self.urdf_path}")
        logger.info(f"Using URDF path: {self.urdf_path}")


        self._temp_dir = tempfile.TemporaryDirectory(prefix="a2d_ikpy_")
        self.left_urdf_path = _write_chain_urdf(
            self.urdf_path, self._temp_dir.name, "a2d_left_chain.urdf", ikconfig.left_chain
        )
        logger.info(f"Left chain is: {ikconfig.left_chain}")
        self.right_urdf_path = _write_chain_urdf(
            self.urdf_path, self._temp_dir.name, "a2d_right_chain.urdf", ikconfig.right_chain
        )
        logger.info(f"Right chain is: {ikconfig.right_chain}")


        self.left_chain = Chain.from_urdf_file(
            str(self.left_urdf_path),
            active_links_mask=_active_mask(ikconfig.left_chain, ikconfig.left_movable_joints),
        )
        logger.info(f"Left chain active: {ikconfig.left_movable_joints}")
        self.right_chain = Chain.from_urdf_file(
            str(self.right_urdf_path),
            active_links_mask=_active_mask(ikconfig.right_chain, ikconfig.right_movable_joints),
        )
        logger.info(f"Right chain active: {ikconfig.right_movable_joints}")
        self.left_joint_names = list(ikconfig.left_movable_joints)
        self.right_joint_names = list(ikconfig.right_movable_joints)
        self.left_arm_joint_names = [
            name
            for name in self.left_joint_names
            if name != "left_robotiq_finger_joint" and name not in WAIST_JOINT_NAMES
        ]
        # 左臂 + 腰部两关节：腰部参与 IK 的求解变量
        self.left_arm_waist_joint_names = list(WAIST_JOINT_NAMES) + list(self.left_arm_joint_names)
        self.right_arm_joint_names = [
            name
            for name in self.right_joint_names
            if name != "right_robotiq_finger_joint" and name not in WAIST_JOINT_NAMES
        ]
        self.right_locked_joint_names = list(ikconfig.right_locked_joints)
        self.left_locked_joint_names = list(ikconfig.left_locked_joints)

        # 臂部专用链：只有 7 个手臂关节参与 IK 优化；
        # 腰部（升降/旋转）和夹爪手指不 active，其值由调用方通过
        # waist_lift / waist_pitch / gripper_joint 固定注入。
        self.left_arm_chain = Chain.from_urdf_file(
            str(self.left_urdf_path),
            active_links_mask=_active_mask(ikconfig.left_chain, self.left_arm_joint_names),
        )
        logger.info(f"Left arm chain active: {self.left_arm_joint_names}")
        # 左臂 + 腰部链：腰部升降/旋转也作为 IK 优化变量
        self.left_arm_waist_chain = Chain.from_urdf_file(
            str(self.left_urdf_path),
            active_links_mask=_active_mask(ikconfig.left_chain, self.left_arm_waist_joint_names),
        )
        logger.info(f"Left arm+waist chain active: {self.left_arm_waist_joint_names}")
        # 右臂链：腰部固定，只有 7 个手臂关节 active
        self.right_arm_chain = Chain.from_urdf_file(
            str(self.right_urdf_path),
            active_links_mask=_active_mask(ikconfig.right_chain, self.right_arm_joint_names),
        )
        logger.info(f"Right arm chain active: {self.right_arm_joint_names}")

        self.left_limits = _joint_limits(self.urdf_path, self.left_locked_joint_names + self.left_joint_names)
        self.right_limits = _joint_limits(
            self.urdf_path, self.right_locked_joint_names + self.right_joint_names
        )

    def close(self):
        self._temp_dir.cleanup()

    def zero_left_joints(self):
        return {name: 0.0 for name in self.left_joint_names}

    def zero_right_joints(self):
        return {name: 0.0 for name in self.right_joint_names}

    def zero_right_locked_joints(self):
        return {name: 0.0 for name in self.right_locked_joint_names}

    def _full_position(self, chain, values, movable_names, extra_values=None):
        joint_values = _as_joint_dict(values, movable_names)
        if extra_values:
            joint_values.update(extra_values)

        full = np.zeros(len(chain.links))
        for index, link in enumerate(chain.links):
            if link.name in joint_values:
                full[index] = joint_values[link.name]
        return full

    def _result_dict(self, chain, solution, joint_names):
        result = {}
        for index, link in enumerate(chain.links):
            if link.name in joint_names:
                result[link.name] = float(solution[index])
        return result

    def _forward(self, chain, values, joint_names, extra_values=None):
        full = self._full_position(chain, values, joint_names, extra_values)
        return chain.forward_kinematics(full)

    def _inverse(self, chain, target_pose, joint_names, initial_position=None, extra_values=None, orientation_mode="all"):
        matrix = _as_pose_matrix(target_pose)
        initial = self._full_position(chain, initial_position, joint_names, extra_values)
        kwargs = {
            "target_position": matrix[:3, 3],
            "initial_position": initial,
        }
        if orientation_mode is not None:
            kwargs["target_orientation"] = matrix[:3, :3]
            kwargs["orientation_mode"] = orientation_mode

        solution = chain.inverse_kinematics(**kwargs)
        return self._result_dict(chain, solution, joint_names)

    def forward_left(self, joint_values=None):
        return self._forward(self.left_chain, joint_values, self.left_joint_names)

    def forward_left_arm(self, joint_values=None, gripper_joint=0.0, waist_lift=None,
                         waist_pitch=None, use_waist=False):
        extra_values = {"left_robotiq_finger_joint": gripper_joint}
        if waist_lift is not None:
            extra_values["idx01_waist_lift_joint"] = waist_lift
        elif not use_waist:
            extra_values["idx01_waist_lift_joint"] = 0.0
        if waist_pitch is not None:
            extra_values["idx02_waist_pitch_joint"] = waist_pitch
        elif not use_waist:
            extra_values["idx02_waist_pitch_joint"] = 0.0
        if use_waist:
            return self._forward(
                self.left_arm_waist_chain,
                joint_values,
                self.left_arm_waist_joint_names,
                extra_values=extra_values,
            )
        return self._forward(
            self.left_arm_chain,
            joint_values,
            self.left_arm_joint_names,
            extra_values=extra_values,
        )

    def forward_right(self, joint_values=None, locked_values=None):
        return self._forward(
            self.right_chain,
            joint_values,
            self.right_joint_names,
            extra_values=_as_joint_dict(locked_values, self.right_locked_joint_names),
        )

    def forward_right_arm(self, joint_values=None, gripper_joint=0.0, locked_values=None,
                          waist_lift=0.0, waist_pitch=0.0):
        extra_values = _as_joint_dict(locked_values, self.right_locked_joint_names)
        extra_values["right_robotiq_finger_joint"] = gripper_joint
        extra_values["idx01_waist_lift_joint"] = waist_lift
        extra_values["idx02_waist_pitch_joint"] = waist_pitch
        return self._forward(
            self.right_arm_chain,
            joint_values,
            self.right_arm_joint_names,
            extra_values=extra_values,
        )

    def inverse_left(self, target_pose, initial_position=None, orientation_mode="all"):
        return self._inverse(
            self.left_chain,
            target_pose,
            self.left_joint_names,
            initial_position=initial_position,
            orientation_mode=orientation_mode,
        )

    def inverse_left_arm(self, target_pose, initial_position=None, gripper_joint=0.0,
                         waist_lift=None, waist_pitch=None, orientation_mode="all",
                         use_waist=False):
        extra_values = {"left_robotiq_finger_joint": gripper_joint}
        if waist_lift is not None:
            extra_values["idx01_waist_lift_joint"] = waist_lift
        elif not use_waist:
            extra_values["idx01_waist_lift_joint"] = 0.0
        if waist_pitch is not None:
            extra_values["idx02_waist_pitch_joint"] = waist_pitch
        elif not use_waist:
            extra_values["idx02_waist_pitch_joint"] = 0.0
        if use_waist:
            # 腰部两个关节作为 IK 优化变量；waist_lift/waist_pitch 作为初始种子
            return self._inverse(
                self.left_arm_waist_chain,
                target_pose,
                self.left_arm_waist_joint_names,
                initial_position=initial_position,
                extra_values=extra_values,
                orientation_mode=orientation_mode,
            )
        return self._inverse(
            self.left_arm_chain,
            target_pose,
            self.left_arm_joint_names,
            initial_position=initial_position,
            extra_values=extra_values,
            orientation_mode=orientation_mode,
        )

    def inverse_right(self, target_pose, initial_position=None, locked_values=None, orientation_mode="all"):
        return self._inverse(
            self.right_chain,
            target_pose,
            self.right_joint_names,
            initial_position=initial_position,
            extra_values=_as_joint_dict(locked_values, self.right_locked_joint_names),
            orientation_mode=orientation_mode,
        )

    def inverse_right_arm(self, target_pose, initial_position=None, gripper_joint=0.0, locked_values=None,
                          waist_lift=0.0, waist_pitch=0.0, orientation_mode="all"):
        extra_values = _as_joint_dict(locked_values, self.right_locked_joint_names)
        extra_values["right_robotiq_finger_joint"] = gripper_joint
        extra_values["idx01_waist_lift_joint"] = waist_lift
        extra_values["idx02_waist_pitch_joint"] = waist_pitch
        return self._inverse(
            self.right_arm_chain,
            target_pose,
            self.right_arm_joint_names,
            initial_position=initial_position,
            extra_values=extra_values,
            orientation_mode=orientation_mode,
        )


def create_kinematics(urdf_path=ikconfig.urdf_path):
    return A2DKinematics(urdf_path=urdf_path)
