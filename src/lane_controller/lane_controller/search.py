"""Поиск потерянной полосы: робот стоит и поворачивается на месте туда и обратно."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SearchConfig:
    # угловая скорость поиска, рад/с; 0 — не искать, стоять до появления полосы
    search_rate: float = 0.0
    # сколько секунд стоять без полосы до начала поиска (блик мог уйти сам)
    search_after: float = 1.0
    # поворот в каждую сторону от курса, на котором полоса пропала, рад
    search_angle: float = 0.6
    # сколько раз пройти туда и обратно, потом стоять
    search_rounds: int = 2
    # Если на кадре разница между светлым и тёмным меньше этой, объектив закрыт, и искать
    # нечего: робот просто стоит. На трассе она больше 100, под ладонью около 30.
    search_min_contrast: float = 60.0

    def validate(self):
        values = (self.search_rate, self.search_after, self.search_angle)
        if not all(math.isfinite(v) and v >= 0 for v in values):
            raise ValueError('search parameters must be finite and nonnegative')
        if self.search_rate > 1.0 or not 0.1 <= self.search_angle <= 1.2 \
                or not 1 <= self.search_rounds <= 10 \
                or not 0 <= self.search_min_contrast <= 255:
            raise ValueError('search parameters out of range')


class Search:
    """Угловая скорость на каждый кадр без полосы: сначала туда, где полоса была в последний раз."""

    # полоса считается найденной, если видна столько секунд подряд
    FOUND = 1.0

    def __init__(self, config):
        self.config = config
        self.side = 1.0
        self.reset()

    def reset(self):
        self.since = None
        self.seen = None
        self.stamp = None
        self.turned = 0.0
        self.heading = None
        self.goals = None

    def found(self, angle, stamp):
        """Полоса видна, цель в angle рад от курса (вправо +)."""
        if abs(angle) > 0.05:
            self.side = -math.copysign(1.0, angle)
        if self.seen is None:
            self.seen = stamp
        elif stamp - self.seen >= self.FOUND:
            self.reset()
            self.seen = stamp

    def step(self, stamp, heading=None):
        """Полосы нет и робот стоит; heading — курс по одометрии или None. Поворот, рад/с."""
        cfg = self.config
        self.seen = None
        if cfg.search_rate <= 0:
            return 0.0
        if self.since is None:
            self.since = stamp
        if stamp - self.since < cfg.search_after:
            self.stamp = None
            self.heading = heading
            return 0.0
        if self.goals is None:
            self.goals = [self.side * cfg.search_angle, -self.side * cfg.search_angle] \
                * cfg.search_rounds + [0.0]
            self.rate = 0.0
        # сколько повернулись с прошлого кадра: по одометрии, без неё — по своей команде
        if heading is not None and self.heading is not None:
            self.turned += math.remainder(heading - self.heading, math.tau)
        elif self.stamp is not None:
            self.turned += self.rate * min(0.5, stamp - self.stamp)
        self.heading, self.stamp = heading, stamp
        while self.goals and abs(self.goals[0] - self.turned) < 0.05:
            self.goals.pop(0)
        self.rate = math.copysign(cfg.search_rate, self.goals[0] - self.turned) \
            if self.goals else 0.0
        return self.rate
