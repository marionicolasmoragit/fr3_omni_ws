# Arquitectura

Qué nodos hay, en qué equipo corren y qué se envían. Lo que hace cada uno por dentro está en el README de su
paquete.

## Vista general

```
 PORTÁTIL (contenedor, ROS 2 Jazzy)          │  PC DEL ROBOT (ROS 2 Humble, tiempo real)
                                             │
  ┌──────────────────┐                       │
  │ sensable_phantom │  driver del Omni      │
  └──┬───────────▲───┘                       │
     │ ① pose    │ ② fuerza                  │
     │   botones │                           │
  ┌──▼───────────┴───┐   ③ objetivo          │   ┌──────────────┐  ⑥ /target_pose  ┌───────┐  par   ┌─────┐
  │                  │───────────────────────┼──►│              │─────────────────►│ CRISP │───────►│ FR3 │
  │   omni_teleop    │   ④ pose real, estado │   │ teleop_gate  │                  └───────┘ 1 kHz  └──┬──┘
  │                  │◄──────────────────────┼───│              │◄── TF (pose) ────────────────────────┤
  │                  │                       │   └──────▲───────┘                                      │
  │                  │   ⑤ fuerza háptica    │          │ ⑦ fuerza de contacto                         │
  │                  │◄──────────────────────┼───┌──────┴──────────┐ ⑧ fuerza estimada                 │
  │                  │                       │   │ wrench_feedback │◄──────────────────────────────────┤
  │                  │                       │   └─────────────────┘                                   │
  │                  │   ⑨ orden de pinza    │   ┌────────────────┐  ⑩ acciones   ┌────────────────┐   │
  │                  │───────────────────────┼──►│ gripper_button │──────────────►│ franka_gripper │───┘
  └──────────────────┘                       │   └───────▲────────┘               └────────────────┘
                                             │           │ estado del gate
                                             │   ┌───────┴──────────┐
                                             │   │ teleop_watchdog  │──► desarma el gate si algo falla
                                             │   └──────────────────┘    (vigilante)
```

## Qué viaja por cada flecha

| Nº | Topic o acción | De → a |
|---|---|---|
| ① | `/arm/measured_cp`, `/arm/front`, `/arm/back` | `sensable_phantom` → `omni_teleop` |
| ② | `/arm/servo_cf` | `omni_teleop` → `sensable_phantom` |
| ③ | `/teleop/target_pose_raw` | `omni_teleop` → `teleop_gate` |
| ④ | `/teleop/measured_pose`, `/teleop/status` | `teleop_gate` → `omni_teleop` |
| ⑤ | `/teleop/haptic_wrench` | `wrench_feedback` → `omni_teleop` |
| ⑥ | `/target_pose` | `teleop_gate` → CRISP |
| ⑦ | `/teleop/contact_wrench` | `wrench_feedback` → `teleop_gate` |
| ⑧ | `/franka_robot_state_broadcaster/external_wrench_in_base_frame` | Franka → `wrench_feedback` |
| ⑨ | `/teleop/gripper_toggle` | `omni_teleop` → `gripper_button` |
| ⑩ | `/franka_gripper/grasp`, `/franka_gripper/move` | `gripper_button` → `franka_gripper` |

## Quién decide qué

| Nodo | Responsabilidad |
|---|---|
| `omni_teleop` | qué quiere hacer el operador: mapeo, clutch y botones |
| `teleop_gate` | qué se permite: límites de posición, velocidad y fuerza |
| CRISP | cómo mover las siete articulaciones para alcanzar la pose |
| `teleop_watchdog` | si el sistema está sano: reflejos, datos congelados y nodos caídos |

El gate revisa cada orden, 200 veces por segundo. El vigilante mira desde fuera cada pocos segundos, avisa y,
si es grave, desarma.

## Conexiones que no aparecen en el dibujo

- `/teleop/status` lo escuchan también `gripper_button` y el vigilante.
- Armar y desarmar: servicio `/teleop_gate/enable`. Lo llama el operador, desde la interfaz o una
  terminal; el vigilante y los lanzadores solo lo usan para desarmar.
- Poner a cero la fuerza: servicio `/wrench_feedback/zero_bias`, al arrancar.
- La interfaz del operador (`fr3_operator_ui`, en el portátil) escucha el estado y la pose del gate,
  la fuerza de contacto, la pinza, el botón `front` y el log de `omni_teleop`. No publica en topics
  de control: solo llama a `/teleop_gate/enable` y `/wrench_feedback/zero_bias`.
- El vigilante (`scripts/vigilante_teleop.py`) lee además las articulaciones y el estado del robot,
  el registro del arranque, la lista de nodos y si alguien publica ③.
- `gripper_button` lee la anchura de la pinza en `/franka_gripper/joint_states`.

Los dos ordenadores se comunican por cable, en el dominio ROS 10 ([`red.md`](red.md)). Para teleoperar solo
hacen falta entre ellos ③, ④, ⑤ y ⑨.
