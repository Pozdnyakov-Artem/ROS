"""Станции трассы по именам; порядок прохождения задаёт параметр mission.stations."""

from robocar_mission import parking

# имя -> класс станции (наследник mission.Station с атрибутом Config — dataclass параметров)
STATIONS = {}
STATIONS['PARKING'] = parking.Parking
