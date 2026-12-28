"""The pilot's side of every flying command: window, keys, and the take off/land button.

Take off and land are one button and the drone never says whether it is flying, so `Pilot`
keeps the only guess. After a link drop nobody knows: the drone lands itself when it stops
hearing us, and pressing the button then would make it take off again.
"""
import time

from m20_sim.protocol import CENTER

from .link import NO_REPLY
from .types import Controls

HELP = ("W/S up/down   A/D turn   arrows move   SPACE take off or land   "
        "X EMERGENCY STOP   ESC quit")
FLIGHT_KEYS = {"w", "s", "a", "d", "up", "down", "left", "right"}
NO_SENDING = 0.5        # seconds without sending anything that count as a link drop
CONFIRM = 10.0          # seconds in which a second press counts as "I looked"
QUIT_AGAIN = 3.0        # seconds in which a second ESC quits although it may be flying
LOOK = "LINK LOST: it may have landed. LOOK at the drone."


class Window:
    """Shows video and tracks held keys. Must be used from the main thread."""

    def __init__(self, title):
        import pygame
        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode((960, 588))
        pygame.display.set_caption(title)
        self.font, self.big = pygame.font.Font(None, 22), pygame.font.Font(None, 44)
        self.held = set()

    def pressed(self):
        """Return the names of keys pressed since the last call; "quit" if closed."""
        pg, new = self.pg, []
        for e in pg.event.get():
            if e.type == pg.QUIT:
                new.append("quit")
            elif e.type == pg.KEYDOWN:
                name = pg.key.name(e.key)
                self.held.add(name)
                new.append(name)
            elif e.type == pg.KEYUP:
                self.held.discard(pg.key.name(e.key))
            elif e.type == pg.WINDOWFOCUSLOST:
                self.held.clear()       # we won't hear these keys being released
        return new

    def draw(self, image, *lines, alert=""):
        pg = self.pg
        self.screen.fill((25, 25, 25))
        if image is not None:
            h, w = image.shape[:2]
            picture = pg.image.frombuffer(image[..., ::-1].tobytes(), (w, h), "RGB")
            self.screen.blit(pg.transform.smoothscale(picture, (960, 528)), (0, 0))
        for i, line in enumerate(lines):
            self.screen.blit(self.font.render(line, True, (235, 235, 235)), (10, 534 + 26 * i))
        if alert:
            pg.draw.rect(self.screen, (190, 0, 0), (0, 0, 960, 40 + 40 * alert.count("\n") + 20))
            for i, line in enumerate(alert.split("\n")):
                self.screen.blit(self.big.render(line, True, (255, 255, 255)), (16, 14 + 40 * i))
        pg.display.flip()

    def close(self):
        self.pg.quit()


def sticks(held, tilt=45, turn=60, climb=60):
    """Controls for the keys held down. Letting go centres the stick."""
    axis = lambda more, less, size: CENTER + size * ((more in held) - (less in held))
    return Controls(roll=axis("right", "left", tilt), pitch=axis("up", "down", tilt),
                    throttle=axis("w", "s", climb), yaw=axis("d", "a", turn))


class Pilot:
    """Handles the keys that mean the same everywhere, and owns the take off/land button.

    `flying` is our guess: True, False, or None when only a human can tell.
    """

    def __init__(self, link, window=None, log=lambda name, **fields: None):
        self.link, self.window, self.log = link, window, log
        self.flying, self.may_have_landed, self.quit, self.note = False, False, False, ""
        self._used = False              # the button has been pressed
        self._warned = self._quit_asked = float("-inf")
        self._began, self._stalls = time.monotonic(), 0

    def keys(self, now, space=True):
        """Act on X, ESC and, if `space`, SPACE. Return all keys pressed since the last call."""
        keys = self.window.pressed()
        for key in keys:
            if key == "x":
                self.emergency_stop()
            elif key == "space" and space:
                self.press(now)
            elif key in ("escape", "quit"):
                if self.flying is False or now - self._quit_asked < QUIT_AGAIN:
                    self.quit = True
                self._quit_asked = now
                self.note = "The drone may still be FLYING. Land first, or press ESC again."
        return keys

    def sticks(self):
        return sticks(self.window.held)

    # -- the button --
    def confirming(self, now):
        """Has a press been held back, so that the next one counts?"""
        return now - self._warned <= CONFIRM

    def press(self, now):
        """Press take off/land. Return False if it wasn't sent. After a link drop, only a
        second press counts."""
        if self.may_have_landed and not self.confirming(now):
            self._warned, self.note = now, "SPACE not sent"
            self.log("press held back")
            return False
        ok = self.link.press_toggle()
        self.log("toggle", accepted=ok)
        self.note = "take off / land pressed" if ok else "too soon: press ignored"
        if ok:
            self._used, self.may_have_landed, self._warned = True, False, float("-inf")
            if self.flying is not None:
                self.flying = not self.flying
        return ok

    def emergency_stop(self):
        self.link.emergency_stop()
        self.log("emergency stop")
        self.note = "EMERGENCY STOP sent"
        if self.link.alive():
            self.flying = False
        elif self._used:
            self.flying = None          # it may not have arrived

    def watch(self, now):
        """Notice a link drop once the button has been used. Return what was lost, or None.

        Lost video doesn't count: on 2026-12-28 it stopped 29 times in two flights while the drone
        flew on, and holding back the button then kept the pilot from landing.
        """
        gaps = [gap for _, gap in self.link.stalls[self._stalls:]]
        self._stalls += len(gaps)
        for gap in gaps:
            self.log("stall", seconds=round(gap, 3))
            self.note = f"STALL: nothing sent for {gap * 1000:.0f} ms"
        if not self._used:
            return None
        lost = ("replies" if now - (self.link.last_reply_time or self._began) > NO_REPLY
                else "sending" if max(gaps, default=0) > NO_SENDING else None)
        if lost:
            if not self.may_have_landed:
                self.log("link lost", what=lost)
            self.may_have_landed = True
            if self.flying:
                self.flying = None
        return lost

    def alert(self, now, video=True):
        """What the pilot must see at once, or ""."""
        if self.may_have_landed:
            return f"{LOOK}\nFlying? Press SPACE {'again' if self.confirming(now) else 'twice'} to land."
        if self.flying is not False and not video:
            return "NO VIDEO. Watch the drone. SPACE still lands."
        return ""
