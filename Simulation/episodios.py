"""
episodios.py - Corre muchos episodios en paralelo (lo usan evaluar.py y entrenar.py).

Cada proceso arma su propio robot una sola vez y despues solo cambia el controlador
(ganancias) y el escenario de cada episodio.
"""
import multiprocessing as mp
import os
import signal

_CFG = None
_ROBOT = None
_LAST = None


def _init_worker(cfg):
    global _CFG
    _CFG = cfg
    try:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl+C lo maneja el proceso principal
    except (ValueError, AttributeError):
        pass


def _get_robot(kind):
    global _ROBOT
    if _ROBOT is None:
        import model_builder as mb
        from robot import Robot
        path = os.path.join(mb.HERE, f".sdp27_proceso_{os.getpid()}.xml")
        _ROBOT = Robot(dict(_CFG), kind, xml_path=path)
        try:
            os.remove(path)
        except OSError:
            pass
    return _ROBOT


def run_task(task):
    """task = (controlador, cambios_de_ganancias, escenario, semilla, duracion)"""
    global _LAST
    kind, updates, scenario, seed, duration = task
    robot = _get_robot(kind)
    key = (kind, tuple(sorted((updates or {}).items())))
    if key != _LAST:
        robot.set_controller(updates, kind)
        _LAST = key
    try:
        return robot.run_episode(scenario, duration=duration, seed=seed)
    except Exception as e:                       # un episodio roto no debe parar todo
        return dict(exito=False, t_caida=0.0, causa=f"error: {e!r}", incl_rms_deg=90.0, incl_max_deg=90.0,
                    vel_err_rms=1.0, deriva_m=0.0, bateria_A_max=0.0, bateria_A_media=0.0,
                    fusible_calor_max=0.0, energia_Wh=0.0, corriente_rueda_max=0.0, corriente_rueda_media=0.0)


class Evaluador:
    """with Evaluador(cfg, procesos) as ev:  resultados = ev.map(tareas)"""

    def __init__(self, cfg, procesos=None):
        n = procesos if procesos else max(1, (os.cpu_count() or 2) - 1)
        self.procesos = n
        self.cfg = cfg
        self.pool = None

    def __enter__(self):
        if self.procesos > 1:
            ctx = mp.get_context("spawn")
            self.pool = ctx.Pool(self.procesos, initializer=_init_worker, initargs=(self.cfg,))
        else:
            _init_worker(self.cfg)
            try:
                signal.signal(signal.SIGINT, signal.default_int_handler)
            except (ValueError, AttributeError):
                pass
        return self

    def map(self, tasks):
        if self.pool is None:
            return [run_task(t) for t in tasks]
        return self.pool.map(run_task, tasks, chunksize=1)

    def __exit__(self, *exc):
        if self.pool is not None:
            self.pool.terminate()
            self.pool.join()
        return False
