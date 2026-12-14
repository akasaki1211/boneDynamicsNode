"""
Create a Maya UI for comparing boneDynamicsNode behavior at different FPS settings.

The dialog creates multiple bone chains and lets you compare parameter presets
using root movement or target rotation animation. It also scales the scene and
playback range for 15, 24, 30, 60, or 120 FPS.

Run this script in Maya's Python Script Editor after loading the boneDynamicsNode plugin.

The UI's "Create Scene" button generates a fresh comparison scene, and changing
the FPS or preset updates the scene or existing nodes.
"""

from typing import List, Tuple, Sequence, Dict, Any, Optional

from maya import cmds

try: 
    from PySide6 import QtWidgets
    from shiboken6 import wrapInstance
except ImportError:
    from PySide2 import QtWidgets
    from shiboken2 import wrapInstance

import bdn


# Configuration
REFERENCE_FPS = 30
TIME_RANGE = (0, 200)
JOINT_COUNT = 5
JOINT_LENGTH = 4.0

PRESETS = {
    "Basic Comparison": [
        {"damping": 0.1, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.2, "elasticity": 60.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.2, "elasticity": 60.0, "stiffness": 0.05, "gravityMultiply": 0.0},
        {"damping": 0.5, "elasticity": 200.0, "stiffness": 0.0, "gravityMultiply": 0.1},
    ],
    "Damping Comparison": [
        {"damping": 0.0, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.1, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.3, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 1.0, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
    ],
    "Elasticity Comparison": [
        {"damping": 0.0, "elasticity": 0.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.0, "elasticity": 10.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.0, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.0, "elasticity": 100.0, "stiffness": 0.0, "gravityMultiply": 0.0},
    ],
    "Stiffness Comparison": [
        {"damping": 0.0, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.0, "elasticity": 30.0, "stiffness": 0.1, "gravityMultiply": 0.0},
        {"damping": 0.0, "elasticity": 30.0, "stiffness": 0.3, "gravityMultiply": 0.0},
        {"damping": 0.0, "elasticity": 30.0, "stiffness": 1.0, "gravityMultiply": 0.0},
    ],
    "Gravity Comparison": [
        {"damping": 0.2, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.0},
        {"damping": 0.2, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.1},
        {"damping": 0.2, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 0.5},
        {"damping": 0.2, "elasticity": 30.0, "stiffness": 0.0, "gravityMultiply": 1.0},
    ],
}

FPS = {
    'game': 15,
    'film': 24,
    'ntsc': 30,
    'ntscf': 60,
    '120fps': 120
}


def get_time_scale() -> float:
    unit_fps = cmds.currentUnit(q=True, time=True)
    return FPS[unit_fps] / REFERENCE_FPS


def reset_time():
    cmds.currentTime(0)
    cmds.refresh(f=True)


def set_fps(unit: str):
    cmds.currentUnit(time=unit, updateAnimation=True)
    time_scale = get_time_scale()
    start = TIME_RANGE[0] * time_scale
    end = TIME_RANGE[1] * time_scale
    cmds.playbackOptions(ast=start, min=start, aet=end, max=end, ps=0, mps=1.0)

    for bd_node in cmds.ls(type='boneDynamicsNode') or []:
        cmds.setAttr(f'{bd_node}.fps', FPS[unit])

    reset_time()


def create_chain(
        prefix: str, 
        count: int = 5, 
        length: float = 4.0, 
        root_jo: Sequence = (0, 0, -90)
    ) -> Tuple[str, List[str], List[str]]:

    root = cmds.createNode('transform', n=f'{prefix}_root')
    
    def create_joints(suffix: str, radius: float, attrs: Optional[Dict[str, Any]] = None):
        
        joints = []

        cmds.select(root, r=True)

        for i in range(count):
            jnt = cmds.joint(n=f'{prefix}_{i}{suffix}', p=[i * length, 0, 0])
            cmds.setAttr(f'{jnt}.radius', radius)
            for at, v in (attrs or {}).items():
                cmds.setAttr(f'{jnt}.{at}', v)
            joints.append(jnt)

        cmds.select(cl=True)

        cmds.setAttr(f'{joints[0]}.jointOrient', *root_jo, type='double3')

        return joints

    joints = create_joints('_jnt', 1.0, attrs={'radius': 1})
    targets = create_joints('_target_jnt', 0.2, attrs={'radius': .2, 'overrideEnabled': 1, 'overrideDisplayType': 1})
    
    return root, joints, targets


def setup_dynamics(joints: List[str], targets: List[str], case_index: int, params: Optional[Dict[str, Any]] = None):
    
    for bone, end, tgt in zip(joints[:-1], joints[1:], targets[:-1]):
        bdn.create_dynamics_node(
            bone,
            end,
            scalable=True, 
            target_bone=tgt, 
            connect_target_scale=True,
            set_name=f'boneDynamicsNode_case{case_index}_set',
            **(params or {})
        )


def setup_animation(root: str, targets: List[str], mode: str, index: int):

    time_scale = get_time_scale()

    # root initial pos
    init_tx = index * 35
    cmds.setAttr(f'{root}.tx', init_tx)

    # Set Key Frames
    if mode == "move":
        cmds.setKeyframe(root, at='tx', t=0, v=init_tx)
        cmds.setKeyframe(root, at='tx', t=30 * time_scale, v=init_tx + 30)
        cmds.setAttr(f'{targets[0]}.v', 0)

    elif mode == "target":
        for tgt in targets[:-1]:
            cmds.setKeyframe(tgt, at='rz', t=0, v=0)
            cmds.setKeyframe(tgt, at='rz', t=5 * time_scale, v=40)


def apply_preset(preset_name: str):
    
    cases = PRESETS.get(preset_name)
    if cases is None:
        return
    
    for i, params in enumerate(cases):
        bd_node_set = f'boneDynamicsNode_case{i}_set'

        if not cmds.objExists(bd_node_set):
            continue

        bd_nodes = cmds.sets(bd_node_set, q=True) or []
        for bd_node in bd_nodes:
            if cmds.nodeType(bd_node) != 'boneDynamicsNode':
                continue

            for attr, value in params.items():
                if cmds.attributeQuery(attr, node=bd_node, exists=True):
                    cmds.setAttr(f'{bd_node}.{attr}', value)

    reset_time()


def prepare_scene(mode: str, preset_name: str, time_unit: str = 'ntsc'):
    
    cmds.file(new=True, f=True)
    set_fps(time_unit)
    cmds.playbackOptions(ps=0.0, mps=1.0)
    
    chain_count = len(PRESETS.get(preset_name, []))
    for i in range(chain_count):
        root, joints, targets = create_chain(f"chain{i}", count=JOINT_COUNT, length=JOINT_LENGTH)
        setup_dynamics(joints, targets, i)
        setup_animation(root, targets, mode, i)

    apply_preset(preset_name)

    cmds.select(cl=True)
    reset_time()


class TestDialog(QtWidgets.QDialog):

    def __init__(self, parent=None, *args, **kwargs):
        super(TestDialog, self).__init__(parent, *args, **kwargs)
        
        self.setWindowTitle('Bone Dynamics Test')

        self.move_radio = QtWidgets.QRadioButton("Move root")
        self.target_radio = QtWidgets.QRadioButton("Rotate targets")
        self.move_radio.setChecked(True)
        animation_layout = QtWidgets.QHBoxLayout()
        animation_layout.addWidget(self.move_radio)
        animation_layout.addWidget(self.target_radio)

        create_button = QtWidgets.QPushButton("Create Scene")
        create_button.clicked.connect(self._create_scene)
        
        self.preset_combo = QtWidgets.QComboBox()
        self.preset_combo.addItems(list(PRESETS.keys()))
        self.preset_combo.currentTextChanged.connect(self._apply_preset)

        self.fps_combo = QtWidgets.QComboBox()
        self.fps_combo.addItems(list(FPS.keys()))
        current_unit = cmds.currentUnit(q=True, time=True)
        current_index = self.fps_combo.findText(current_unit)
        self.fps_combo.setCurrentIndex(current_index if current_index >= 0 else 0)
        self.fps_combo.currentTextChanged.connect(set_fps)

        main_layout = QtWidgets.QVBoxLayout(self)
        main_layout.addLayout(animation_layout)
        main_layout.addWidget(create_button)
        main_layout.addWidget(self.preset_combo)
        main_layout.addWidget(self.fps_combo)

    def _create_scene(self, *args):
        mode = "move" if self.move_radio.isChecked() else "target"
        prepare_scene(
            mode,
            self.preset_combo.currentText(),
            self.fps_combo.currentText(),
        )

        # Set camera
        try:
            cmds.xform('persp', ws=True, t=[70, -10, 2000], ro=[0, 0, 0])
            cmds.setAttr("perspShape.nearClipPlane", 100)
            cmds.setAttr("perspShape.focalLength", 450)
        except Exception as e:
            print(f"Error setting camera attributes: {e}")

    def _apply_preset(self, preset_name, *args):
        apply_preset(preset_name)


def show_ui():
    from maya import OpenMayaUI
    ptr = OpenMayaUI.MQtUtil.mainWindow()
    maya_main_window = wrapInstance(int(ptr), QtWidgets.QWidget) if ptr else None
    _window = TestDialog(parent=maya_main_window)
    _window.show()


if __name__ == '__main__':
    show_ui()
