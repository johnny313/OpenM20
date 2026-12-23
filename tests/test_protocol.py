import hashlib
import io
from dataclasses import replace

import pytest
from PIL import Image

from m20_sim import protocol as P


def test_documented_examples():
    c = P.Controls()
    assert P.encode_flight(P.TC, c).hex() == "6680808080000099"
    assert P.encode_flight(P.GL, c).hex() == "66148080808000020000000000000000000002" + "99"
    assert P.encode_flight(P.TC, replace(c, light=True))[5:7] == b"\x40\x40"


def test_roundtrip_and_bad_checksum():
    c = P.Controls(10, 250, 0, 77, stop=True, headless=True, calibrate=True)
    for v in (P.TC, P.GL):
        frame = P.encode_flight(v, c)
        assert P.decode_flight(frame) == (v, c)
        with pytest.raises(ValueError):
            P.decode_flight(frame[:-2] + bytes([frame[-2] ^ 1, 0x99]))


def test_gl_takeoff_and_land_are_indistinguishable():
    assert P.encode_flight(P.GL, P.Controls(takeoff=True)) == P.encode_flight(P.GL, P.Controls(land=True))
    assert P.encode_flight(P.TC, P.Controls(takeoff=True)) != P.encode_flight(P.TC, P.Controls(land=True))


# SHA-256 of the 605-byte headers inside KY UFO 1.9.0, the same in both native libraries.
APP_JPEG_HEADERS = {
    5: "df9ee8fb8538f67d5f1ea85030220e4105e714be2302328435833f2d52a8c1b1",
    10: "af72e0e8fe55ca5fa455a62c38781fbd16ce73166e3b2d7ffd9f22873148f51f",
    25: "0d24f2c66974c35d155d29befcda6791d4c3247ae36888da6f25629d264541cb",
    50: "ef4c70ec8777ed2036923d0ad059dc9b44bed96ecdba38be62f1243dc7307a17",
    75: "4fd75a4cf4141f0a4a9666ce537f38da541744bccb9e7656400156a06b132e63",
    100: "aa02c7b99cf81bb695f325835fca17ab7cbed7d2dd14448d3f52d7016200ee84",
}


@pytest.mark.parametrize("quality", P.QUALITIES)
def test_jpeg_headers_match_the_app(quality):
    header = P.jpeg_header(quality, 640, 360)
    assert hashlib.sha256(header).hexdigest() == APP_JPEG_HEADERS[quality]


def test_native_body_avoids_app_bugs():
    assert len(P.native_body(Image.new("RGB", (640, 360)), 5)) > P.FRAG
    img = Image.effect_noise((640, 360), 60).convert("RGB")
    body = P.native_body(img, 50)
    assert len(body) % P.FRAG
    got = Image.open(io.BytesIO(P.jpeg_header(50, 640, 360) + body + b"\xff\xd9"))
    got.load()
    assert got.size == (640, 360)
