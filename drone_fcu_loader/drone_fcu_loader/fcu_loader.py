"""fcu_loader — carga en PX4 el plan de mission_manager y verifica su relectura (SR-MSN-003).

Recibe /drone/fcu/plan (R-08) y publica /drone/fcu/load_status (R-09). Carga solo con la aeronave desarmada; si algo
falla o cambia, lo reintenta mientras siga desarmada. mission_manager no deja iniciar la misión sin STATE_VERIFIED.

Las transferencias bloquean, así que van en un hilo propio y los callbacks de ROS solo dejan el plan en un buzón.

Parámetros: mavlink_url (enlace propio, distinto del de pilot_confirm_bridge; por defecto el segundo enlace onboard de
PX4 SITL), retry_period_s, param_check_period_s.
"""

import threading
import time
from typing import Optional

import rclpy
from drone_interfaces.msg import FcuLoadStatus
from drone_interfaces.msg import FcuPlan as FcuPlanMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from drone_fcu_loader import loader as L
from drone_fcu_loader.fcu_link import COMPONENT_ID, FcuLink
from drone_fcu_loader.plan import FcuPlan


def plan_from_msg(msg: FcuPlanMsg) -> FcuPlan:
    return FcuPlan(
        plan_hash=msg.plan_hash,
        fences=[(f.inclusion, list(zip(f.lat_deg, f.lon_deg))) for f in msg.fences],
        mission=[(i.command, i.lat_deg, i.lon_deg, i.alt_rel_m) for i in msg.mission],
        params={p.name: int(p.int_value) if p.is_int else float(p.real_value) for p in msg.params})


class FcuLoader(Node):
    def __init__(self) -> None:
        super().__init__('fcu_loader')
        url = self.declare_parameter('mavlink_url', 'udpin:0.0.0.0:14030').value
        self.retry_period_s = self.declare_parameter('retry_period_s', 3.0).value
        self.param_check_period_s = self.declare_parameter('param_check_period_s', 10.0).value
        self.loader = L.Loader(FcuLink(url))
        self.lock = threading.Lock()
        self.inbox: Optional[FcuPlan] = None
        self.published = L.Status()
        self.stopping = threading.Event()

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(FcuLoadStatus, '/drone/fcu/load_status', qos)
        self.create_subscription(FcuPlanMsg, '/drone/fcu/plan', self.on_plan, qos)
        self.create_timer(1.0, self.publish)
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.worker.start()
        self.get_logger().info(f'fcu_loader listo en {url} (componente {COMPONENT_ID}).')

    def on_plan(self, msg: FcuPlanMsg) -> None:
        with self.lock:
            self.inbox = plan_from_msg(msg)
        self.get_logger().info(f'Plan de "{msg.mission_id}" recibido: 0x{msg.plan_hash:08X}')

    def publish(self) -> None:
        with self.lock:
            s = self.published
        msg = FcuLoadStatus(state=s.state, plan_hash=s.plan_hash, message=s.message)
        msg.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

    def report(self, status: L.Status) -> None:
        with self.lock:
            changed = status != self.published
            self.published = status
        if changed:
            log = self.get_logger()
            (log.info if status.state in (L.IDLE, L.LOADING, L.VERIFIED) else log.error)(f'Carga en PX4: {status.message}')
            self.publish()

    def work(self) -> None:
        next_try = next_param_check = 0.0
        while not self.stopping.is_set():
            self.loader.link.poll(0.2)
            with self.lock:
                plan, self.inbox = self.inbox, None
            if plan is not None:
                self.loader.set_plan(plan)
                next_try = 0.0
            if self.loader.plan is None:
                continue
            now = time.monotonic()
            if self.loader.status.state == L.VERIFIED:
                self.report(self.loader.watch())
                # En vuelo no se pregunta por los parámetros: no se carga el enlace y ya no se podría corregir nada
                if self.loader.link.armed is False and now >= next_param_check:
                    self.report(self.loader.recheck_params())
                    next_param_check = time.monotonic() + self.param_check_period_s
            elif now >= next_try:
                if self.loader.link.connected() and self.loader.link.armed is False:
                    self.report(L.Status(L.LOADING, self.loader.plan.plan_hash, 'cargando y releyendo'))
                    self.report(self.loader.load())
                    next_param_check = time.monotonic() + self.param_check_period_s
                elif self.loader.status.state != L.MODIFIED:   # un cambio visto en vuelo se sigue avisando
                    self.report(self.loader.load())            # solo devuelve el motivo por el que no se carga
                next_try = time.monotonic() + self.retry_period_s

    def stop(self) -> None:
        self.stopping.set()
        self.worker.join(timeout=3.0)
        self.loader.link.close()


def main() -> None:
    rclpy.init()
    node = FcuLoader()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
