"""Станции трассы по именам; порядок прохождения задаёт параметр mission.stations."""

from robocar_mission import parking
from robocar_mission.finish import FinishStation
from robocar_mission.gate import GateStation

# имя -> класс станции (наследник mission.Station с атрибутом Config — dataclass параметров)
STATIONS = {}
STATIONS['PARKING'] = parking.Parking
STATIONS[GateStation.name] = GateStation
STATIONS[FinishStation.name] = FinishStation
