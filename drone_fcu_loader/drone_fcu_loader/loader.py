"""Secuencia de carga y verificación de un plan en PX4 (SR-MSN-003). Sin ROS."""

from dataclasses import dataclass
from typing import List, Optional

from drone_fcu_loader.fcu_link import FENCE, MISSION, FcuError, FcuLink
from drone_fcu_loader.plan import FcuPlan, compare_items, param_matches

# FcuLoadStatus.state
IDLE = 0         # sin plan, o a la espera de PX4
LOADING = 1
VERIFIED = 2     # lo que hay en PX4 coincide con el plan
FAILED = 3
MODIFIED = 4     # alguien cambió en PX4 lo que ya estaba verificado


PLAN_IDS_TIMEOUT_S = 5.0   # PX4 publica MISSION_CURRENT a 1 Hz, aproximadamente


@dataclass
class Status:
    state: int = IDLE
    plan_hash: int = 0
    message: str = 'sin plan'


def _check_params(link: FcuLink, plan: FcuPlan) -> List[str]:
    diffs = []
    for name, value in plan.params.items():
        got = link.read_param(name)
        if not param_matches(value, got):
            diffs.append(f'{name} = {got}, debe ser {value}')
    return diffs


class Loader:
    """Carga un plan solo con la aeronave desarmada y vigila después que PX4 lo conserve."""

    def __init__(self, link: FcuLink):
        self.link = link
        self.plan: Optional[FcuPlan] = None
        self.status = Status()
        self._fence_id: Optional[int] = None
        self._mission_id: Optional[int] = None

    def set_plan(self, plan: FcuPlan) -> None:
        self.plan = plan
        self.status = Status(IDLE, plan.plan_hash, 'plan recibido, sin cargar')

    def _set(self, state: int, message: str) -> Status:
        self.status = Status(state, self.plan.plan_hash if self.plan else 0, message)
        return self.status

    def _ground_ok(self) -> Optional[str]:
        if not self.link.connected():
            return 'sin latido de PX4'
        if self.link.armed is not False:
            return 'aeronave armada: no se carga nada'
        return None

    def load(self) -> Status:
        if self.plan is None:
            return self.status
        problems = self.plan.problems()
        if problems:
            return self._set(FAILED, problems[0])
        blocked = self._ground_ok()
        if blocked:
            return self._set(IDLE, blocked)
        fence, mission = self.plan.fence_items(), self.plan.mission_items()
        try:
            for name, value in self.plan.params.items():
                self.link.set_param(name, value)
            self.link.upload(FENCE, fence)
            self.link.upload(MISSION, mission)
            # La verificación es una relectura aparte: no se da por bueno el eco ni el ACK de la carga
            diffs = compare_items('geovalla', fence, self.link.download(FENCE))
            diffs += compare_items('misión', mission, self.link.download(MISSION))
            diffs += _check_params(self.link, self.plan)
            self.link.fence_id = self.link.mission_id = None
            self.link.wait_plan_ids(PLAN_IDS_TIMEOUT_S)
        except FcuError as e:
            return self._set(FAILED, str(e))
        if diffs:
            return self._set(FAILED, 'relectura distinta: ' + '; '.join(diffs[:3]))
        if self.link.armed is not False:
            return self._set(FAILED, 'la aeronave se armó durante la carga')
        if not self.link.fence_id or not self.link.mission_id:
            return self._set(FAILED, 'PX4 no informa de la geovalla y la misión cargadas')
        self._fence_id, self._mission_id = self.link.fence_id, self.link.mission_id
        return self._set(VERIFIED, f'{len(fence)} vértices, {len(mission)} elementos de misión y '
                                   f'{len(self.plan.params)} parámetros verificados')

    def watch(self) -> Status:
        """Barato: compara los identificadores que PX4 publica solo. Vale también en vuelo."""
        if self.status.state != VERIFIED:
            return self.status
        if not self.link.connected():
            return self._set(IDLE, 'sin latido de PX4')
        if self.link.fence_id != self._fence_id:
            return self._set(MODIFIED, 'geovalla cambiada en PX4 tras la verificación')
        if self.link.mission_id != self._mission_id:
            return self._set(MODIFIED, 'misión cambiada en PX4 tras la verificación')
        return self.status

    def recheck_params(self) -> Status:
        """Relee los parámetros: PX4 no avisa por sí solo de que otro los ha cambiado."""
        if self.status.state != VERIFIED or self.plan is None:
            return self.status
        try:
            diffs = _check_params(self.link, self.plan)
        except FcuError as e:
            return self._set(IDLE, str(e))
        if diffs:
            return self._set(MODIFIED, 'parámetros cambiados: ' + '; '.join(diffs[:3]))
        return self.status
