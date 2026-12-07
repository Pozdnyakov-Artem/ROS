"""Станции трассы по именам; порядок прохождения задаёт параметр mission.stations."""

from robocar_mission.construction import Construction

# имя -> класс станции (наследник mission.Station с атрибутом Config — dataclass параметров)
STATIONS = {
    Construction.name: Construction,
}
