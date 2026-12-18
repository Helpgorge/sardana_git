"""Учебные макросы. Не загружаются в работающую Sardana автоматически."""
from sardana.macroserver.macro import macro, Type


@macro([
    ["repetitions", Type.Integer, 3, "Number of acquisitions"],
    ["integration", Type.Float, 1.0, "Integration time, seconds"],
])
def repeat_photons(self, repetitions, integration):
    """Повторить счёт photons_mg без движения моторов. ct не сохраняет скан."""
    if repetitions < 1 or integration <= 0:
        raise ValueError("repetitions >= 1 and integration > 0 required")
    for i in range(repetitions):
        self.checkPoint()
        self.output("Measurement %d/%d", i + 1, repetitions)
        self.execMacro("ct", integration, "photons_mg")


@macro([
    ["motor", Type.Moveable, None, "Motor"],
    ["start", Type.Float, None, "Absolute start in current motor units"],
    ["end", Type.Float, None, "Absolute end in current motor units"],
    ["intervals", Type.Integer, 10, "Number of intervals"],
    ["integration", Type.Float, 1.0, "Integration time, seconds"],
])
def user_scan(self, motor, start, end, intervals, integration):
    """Обычный пошаговый ascan с сохранением и каналами ActiveMntGrp."""
    if intervals < 1 or integration <= 0:
        raise ValueError("intervals >= 1 and integration > 0 required")
    self.execMacro("ascan", motor, start, end, intervals, integration)
