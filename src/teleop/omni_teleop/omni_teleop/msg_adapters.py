"""Adaptadores de mensajes configurables (tipo del driver aún sin confirmar).

Los tipos del driver `sensable_phantom` NO están verificados, así que el
nodo acepta varias alternativas habituales elegidas por parámetro en vez de
fijar una. Si el tipo real no está aquí, añadir un caso en este archivo.
"""
from geometry_msgs.msg import (PoseStamped, TransformStamped, Vector3Stamped,
                               Wrench, WrenchStamped)
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

POSE_TYPES = {'PoseStamped': PoseStamped, 'TransformStamped': TransformStamped}
BUTTON_TYPES = {'Joy': Joy, 'Bool': Bool}
FORCE_TYPES = {'WrenchStamped': WrenchStamped, 'Wrench': Wrench,
               'Vector3Stamped': Vector3Stamped}


def _pick(table, name, what):
    if name not in table:
        raise ValueError(f'{what}="{name}" no soportado; opciones: {sorted(table)}')
    return table[name]


def pose_class(name):
    return _pick(POSE_TYPES, name, 'omni_pose_msg_type')


def button_class(name):
    return _pick(BUTTON_TYPES, name, 'button_msg_type')


def force_class(name):
    return _pick(FORCE_TYPES, name, 'omni_force_msg_type')


def pose_from_msg(msg):
    """-> (frame_id, [x,y,z], [qx,qy,qz,qw])"""
    if isinstance(msg, PoseStamped):
        p, o = msg.pose.position, msg.pose.orientation
        return msg.header.frame_id, [p.x, p.y, p.z], [o.x, o.y, o.z, o.w]
    if isinstance(msg, TransformStamped):
        t, r = msg.transform.translation, msg.transform.rotation
        return msg.header.frame_id, [t.x, t.y, t.z], [r.x, r.y, r.z, r.w]
    raise TypeError(type(msg))


def pose_to_msg(cls, frame_id, stamp, p, q):
    msg = cls()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    if cls is PoseStamped:
        tgt_p, tgt_q = msg.pose.position, msg.pose.orientation
    else:
        tgt_p, tgt_q = msg.transform.translation, msg.transform.rotation
    tgt_p.x, tgt_p.y, tgt_p.z = float(p[0]), float(p[1]), float(p[2])
    tgt_q.x, tgt_q.y, tgt_q.z, tgt_q.w = (float(q[0]), float(q[1]),
                                          float(q[2]), float(q[3]))
    return msg


def button_from_msg(msg, index):
    """-> bool pulsado, o None si el mensaje no trae ese botón."""
    if isinstance(msg, Bool):
        return bool(msg.data)
    if isinstance(msg, Joy):
        if index < 0 or index >= len(msg.buttons):
            return None
        return msg.buttons[index] != 0
    raise TypeError(type(msg))


def force_to_msg(cls, frame_id, stamp, f):
    msg = cls()
    fx, fy, fz = float(f[0]), float(f[1]), float(f[2])
    if cls is WrenchStamped:
        msg.header.frame_id = frame_id
        msg.header.stamp = stamp
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = fx, fy, fz
        # torque se deja a 0: el Omni solo actúa en 3 DOF de fuerza
    elif cls is Wrench:
        msg.force.x, msg.force.y, msg.force.z = fx, fy, fz
    elif cls is Vector3Stamped:
        msg.header.frame_id = frame_id
        msg.header.stamp = stamp
        msg.vector.x, msg.vector.y, msg.vector.z = fx, fy, fz
    else:
        raise TypeError(cls)
    return msg


def force_from_msg(msg):
    if isinstance(msg, WrenchStamped):
        f = msg.wrench.force
    elif isinstance(msg, Wrench):
        f = msg.force
    elif isinstance(msg, Vector3Stamped):
        f = msg.vector
    else:
        raise TypeError(type(msg))
    return [f.x, f.y, f.z]
