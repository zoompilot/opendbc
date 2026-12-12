"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import pytest

from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.mazda.fingerprints import FW_VERSIONS
from opendbc.car.mazda.tests.conftest import Ecu, car_fw
from opendbc.car.mazda.values import CAR, RETROFIT_BODY_ECUS, RETROFIT_PLATFORMS, match_fw_to_car_fuzzy, platform_from_vin
from opendbc.car.vin import VIN_UNKNOWN

# a steer-to-zero EPS a swap donates; the CX-5 2022 list also carries legacy firmware now
DONOR_EPS_FW = b'KSD5-3210X-C-00\x00\x00\x00\x00\x00\x00\x00\x00\x00'
# Versions that exist in no database, standing in for dealer-updated ECUs
UNKNOWN_EPS_FW = b'ZZ99-3210X-Z-99' + b'\x00' * 9
UNKNOWN_ENGINE_FW = b'ZZ99-9999X-Z-99' + b'\x00' * 9
UNKNOWN_ABS_FW = b'ZZ99-8888X-Z-99' + b'\x00' * 9
UNKNOWN_TRANS_FW = b'ZZ99-7777X-Z-99' + b'\x00' * 9
# an Oceania export VIN (real report): no model year, so it never decodes
OCEANIA_VIN = 'JM0TC2WLA00202380'
CX9_2021_ENGINE = FW_VERSIONS[CAR.MAZDA_CX9_2021][(Ecu.engine, 0x7e0, None)][0]


def swap_fw(eps=DONOR_EPS_FW, engine=UNKNOWN_ENGINE_FW, trans=UNKNOWN_TRANS_FW) -> list:
  """A swapped EPS on dealer-updated body ECUs, as the real matcher sees it."""
  return [car_fw(Ecu.eps, 0x730, eps), car_fw(Ecu.engine, 0x7e0, engine),
          car_fw(Ecu.abs, 0x760, UNKNOWN_ABS_FW), car_fw(Ecu.transmission, 0x7e1, trans)]

# Logged firmware responses of the two retrofit cars. Only the engine and transmission are known to
# have come with the body (RETROFIT_PLATFORMS); every other ECU may be a donor part.
FW_ADDRS = {Ecu.eps: 0x730, Ecu.engine: 0x7e0, Ecu.fwdRadar: 0x764, Ecu.abs: 0x760, Ecu.fwdCamera: 0x706,
            Ecu.transmission: 0x7e1}
# the 2016.5 CX-5 KE: a 2022 CX-5 EPS swapped onto first-generation ECUs
KE_REPORT = {
  Ecu.eps: DONOR_EPS_FW,
  Ecu.engine: b'PYAS-188K2-C' + b'\x00' * 12,
  Ecu.fwdRadar: b'G46L-67XA1-C' + b'\x00' * 12,
  Ecu.abs: b'KA0G-437AS-0-03' + b'\x00' * 9,
  Ecu.fwdCamera: b'GMG6-67XK2-G' + b'\x00' * 12,
  Ecu.transmission: b'PYAS-21PS1-D' + b'\x00' * 12,
}
# the 2016 Japan-market Atenza: 2.2 diesel, G46D EPS, a 2018-type GSH7 camera and K131 radar
ATENZA_REPORT = {
  Ecu.eps: b'G46D-3210X-B-00' + b'\x00' * 9,
  Ecu.engine: b'SHBT-188K2-F' + b'\x00' * 12,
  Ecu.fwdRadar: b'K131-67XK2-A' + b'\x00' * 12,
  Ecu.abs: b'GBVH-437K2-B' + b'\x00' * 12,
  Ecu.fwdCamera: b'GSH7-67XK2-S' + b'\x00' * 12,
  Ecu.transmission: b'SHBW-21PS1-B' + b'\x00' * 12,
}
# firmware no platform lists, in place of a different donor part
OTHER_PART_FW = {
  Ecu.eps: UNKNOWN_EPS_FW,
  Ecu.fwdRadar: b'ZZ99-67XK2-Z' + b'\x00' * 12,
  Ecu.abs: UNKNOWN_ABS_FW,
  Ecu.fwdCamera: b'ZZ99-67XK2-Y' + b'\x00' * 12,
}


def report_fw(report: dict, changed: dict | None = None) -> list:
  """A logged report with some ECUs' firmware replaced, keyed by Ecu."""
  changed = changed or {}
  return [car_fw(ecu, FW_ADDRS[ecu], changed.get(ecu, version)) for ecu, version in report.items()]


def make_vin(wmi: str, chassis_code: str, year_code: str) -> str:
  # positions 6-9, 11-17 are arbitrary: the decoder reads the WMI, the model
  # line (positions 4-5) and the model year code (position 10)
  return wmi + chassis_code + '2L50' + year_code + '0' + '000042'


# Real VINs from public listings, one per model year code, with the trim from the listing.
# None marks a model line with no supported platform.
REAL_VINS = [
  # KF 2017-21 -> MAZDA_CX5
  ('JM3KFBDL8H0189068', CAR.MAZDA_CX5),        # 2017 Grand Touring
  ('JM3KFBCM8J0391425', CAR.MAZDA_CX5),        # 2018 Touring
  ('JM3KFBDY8K0524140', CAR.MAZDA_CX5),        # 2019 Grand Touring Reserve
  ('JM3KFBBMXL0721103', CAR.MAZDA_CX5),        # 2020 Sport
  ('JM3KFBEY9M0334140', CAR.MAZDA_CX5),        # 2021 Signature
  # KF 2022-25 -> MAZDA_CX5_2022
  ('JM3KFBEM7N0646584', CAR.MAZDA_CX5_2022),   # 2022 Premium Plus
  ('JM3KFBXY2P0142737', CAR.MAZDA_CX5_2022),   # 2023 2.5 Turbo Signature
  ('JM3KFBCL4R0506329', CAR.MAZDA_CX5_2022),   # 2024 Preferred
  ('JM3KFBAY8S0594547', CAR.MAZDA_CX5_2022),   # 2025 Carbon Turbo
  # JM7 export crossovers carry the same chassis and year fields as JM3
  (make_vin('JM7', 'KF', 'S'), CAR.MAZDA_CX5_2022),  # 2025 CX-5 AWD, Latin America (zoompilot/opendbc#18)
  (make_vin('JM7', 'KF', 'T'), CAR.MAZDA_CX5_2022),  # 2026 CX-5, GCC; KF outside North America (zoompilot/opendbc#21)
  (make_vin('JM7', 'KF', 'L'), CAR.MAZDA_CX5),
  (make_vin('JM7', 'TC', 'P'), CAR.MAZDA_CX9_2021),
  ('JM7TC4WLAS0483192', CAR.MAZDA_CX9_2021),  # 2025 export CX-9, route 02d6a98624adfd3f/00000029
  # TC 2016-20 -> MAZDA_CX9, 2021-23 -> MAZDA_CX9_2021
  ('JM3TCBDY1G0107351', CAR.MAZDA_CX9),        # 2016 Grand Touring
  ('JM3TCBDY2K0314968', CAR.MAZDA_CX9),        # 2019 Grand Touring
  ('JM3TCBBY1L0416377', CAR.MAZDA_CX9),        # 2020 Sport
  ('JM3TCBEYXM0534974', CAR.MAZDA_CX9_2021),   # 2021 Signature
  ('JM3TCBAY3N0628864', CAR.MAZDA_CX9_2021),   # 2022 Touring Plus
  ('JM3TCBDY4P0655571', CAR.MAZDA_CX9_2021),   # 2023 Carbon Edition
  # GL 2017-21 -> MAZDA_6, BN 2017-18 -> MAZDA_3 (Salamanca builds use 3MZ)
  ('JM1GL1U58H1108261', CAR.MAZDA_6),          # 2017 Sport
  ('JM1GL1VM0J1336606', CAR.MAZDA_6),          # 2018 Touring
  ('JM1GL1TYXK1503013', CAR.MAZDA_6),          # 2019 Grand Touring
  ('JM1GL1TY7L1523723', CAR.MAZDA_6),          # 2020 Grand Touring
  ('JM1GL1VM4M1613049', CAR.MAZDA_6),          # 2021 Touring
  ('3MZBN1K71HM135634', CAR.MAZDA_3),          # 2017 Sport
  ('3MZBN1V34JM170702', CAR.MAZDA_3),          # 2018 Touring
  # Unsupported model lines stay unmatched on real VINs too
  ('JM1BPALL3N1522302', None),                 # 2022 Mazda 3 (BP)
  ('3MVDMBEM0LM104467', None),                 # 2020 CX-30 (DM)
]


class TestMazdaVinMatch:

  @pytest.mark.parametrize("vin, expected", REAL_VINS)
  def test_real_listing_vins(self, vin, expected):
    # the resolver, the fuzzy matcher, and the real matcher behind a donor EPS and dealer-updated
    # ECUs: the VIN path is the fork's one addition over upstream
    expected_platforms = {str(expected)} if expected is not None else set()
    assert platform_from_vin(vin) == (str(expected) if expected is not None else None)
    assert match_fw_to_car_fuzzy({}, vin, FW_VERSIONS) == expected_platforms
    exact_match, matches = match_fw_to_car(swap_fw(), vin)
    assert matches == expected_platforms
    assert expected is None or not exact_match

  def test_the_support_log_vin_resolves(self):
    # the KE body from the alpha-long support log, running behind a carried-forward
    # CX-5 2022 platform bundle: the resolver must name its own platform
    assert platform_from_vin('JM3KE4DYXG0877243') == str(CAR.MAZDA_CX5_KE)

  def test_platform_from_vin_rejects_unknown(self):
    assert platform_from_vin(VIN_UNKNOWN) is None
    assert platform_from_vin('JM3KE4DYXG08772') is None  # short

  def test_wrong_wmi_does_not_match(self):
    assert match_fw_to_car_fuzzy({}, make_vin('JM6', 'TC', 'M'), FW_VERSIONS) == set()

  @pytest.mark.parametrize("wmi, chassis_code, year_code", [
    ('JM1', 'BP', 'K'),  # Mazda 3 2019+
    ('JM3', 'DM', 'N'),  # CX-30
    ('JM3', 'KE', 'H'),  # a CX-5 KE past the last supported model year
    ('7MM', 'VA', 'P'),  # CX-50
    ('JM3', 'TC', 'T'),  # a CX-9 past the last supported model year
  ])
  def test_unsupported_models_do_not_match(self, wmi, chassis_code, year_code):
    assert match_fw_to_car_fuzzy({}, make_vin(wmi, chassis_code, year_code), FW_VERSIONS) == set()

  def test_invalid_vin_does_not_match(self):
    assert match_fw_to_car_fuzzy({}, 'JM3KF2L50NI000042', FW_VERSIONS) == set()  # banned character
    assert match_fw_to_car_fuzzy({}, 'JM3KF', FW_VERSIONS) == set()  # too short

  def test_vin_unknown_does_not_match(self):
    # all zeros passes the charset; '00' matches no model line
    assert match_fw_to_car_fuzzy({}, VIN_UNKNOWN, FW_VERSIONS) == set()

  def test_every_vin_field_is_required(self):
    # WMI, model line and model year must all name the platform: a right
    # chassis under a wrong WMI, or a right chassis in an unsupported year,
    # is not evidence
    assert match_fw_to_car_fuzzy({}, make_vin('JM1', 'KF', 'N'), FW_VERSIONS) == set()   # KF is a JM3 line
    assert match_fw_to_car_fuzzy({}, make_vin('3MZ', 'GL', 'K'), FW_VERSIONS) == set()   # GL never built in Mexico
    assert match_fw_to_car_fuzzy({}, make_vin('JM3', 'KF', 'G'), FW_VERSIONS) == set()   # 2016 KF predates the port
    assert match_fw_to_car_fuzzy({}, make_vin('JM3', 'KF', 'N'), FW_VERSIONS) == {str(CAR.MAZDA_CX5_2022)}

  @pytest.mark.parametrize("year_code", ['C', 'D', 'E', 'F', 'G'])
  def test_ke_model_years_name_the_ke_platform(self, year_code):
    # the first-generation CX-5, one platform across its whole 2012-16 run
    assert match_fw_to_car_fuzzy({}, make_vin('JM3', 'KE', year_code), FW_VERSIONS) == {str(CAR.MAZDA_CX5_KE)}

  @pytest.mark.parametrize("vin", [VIN_UNKNOWN, 'JM0TC2WLA0020238', 'JM3KF2L50NI000042', OCEANIA_VIN])
  @pytest.mark.parametrize("eps", [UNKNOWN_EPS_FW, DONOR_EPS_FW, None])
  def test_engine_fallback_runs_whenever_the_vin_names_no_model(self, vin, eps):
    # no VIN, a malformed read or an export VIN: the engine names the platform, whatever the EPS
    live = {(0x7e0, None): {CX9_2021_ENGINE}, (0x760, None): {UNKNOWN_ABS_FW}}
    if eps is not None:
      live[(0x730, None)] = {eps}
    assert match_fw_to_car_fuzzy(live, vin, FW_VERSIONS) == {str(CAR.MAZDA_CX9_2021)}

  def test_engine_fallback_needs_a_known_engine(self):
    donor_only = {(0x730, None): {DONOR_EPS_FW}, (0x7e0, None): {UNKNOWN_ENGINE_FW}, (0x760, None): {UNKNOWN_ABS_FW}}
    assert match_fw_to_car_fuzzy(donor_only, OCEANIA_VIN, FW_VERSIONS) == set()
    assert match_fw_to_car_fuzzy({}, VIN_UNKNOWN, FW_VERSIONS) == set()

  def test_every_engine_version_names_one_platform(self):
    # the engine fallback matches on this ECU alone: a version listed under two platforms
    # would make it ambiguous for both
    owners = {}
    for platform, ecus in FW_VERSIONS.items():
      for version in ecus.get((Ecu.engine, 0x7e0, None), []):
        owners.setdefault(version, set()).add(platform)
    assert {v: p for v, p in owners.items() if len(p) > 1} == {}

  def test_a_shared_engine_version_names_nothing(self):
    engine = b'ZZ99-188K2-Z' + b'\x00' * 12
    offline = {CAR.MAZDA_3: {(Ecu.engine, 0x7e0, None): [engine]}, CAR.MAZDA_6: {(Ecu.engine, 0x7e0, None): [engine]}}
    assert match_fw_to_car_fuzzy({(0x7e0, None): {engine}}, VIN_UNKNOWN, offline) == set()

  @pytest.mark.parametrize("vin", [make_vin('7MM', 'VA', 'P'), make_vin('JM1', 'BP', 'K'), make_vin('JM3', 'DM', 'N')])
  def test_a_vin_naming_an_unsupported_model_stops_the_engine_fallback(self, vin):
    # a readable VIN for a car outside the table is authoritative: an unsupported model can
    # share a listed engine calibration
    live = {(0x7e0, None): {CX9_2021_ENGINE}, (0x730, None): {DONOR_EPS_FW}}
    assert match_fw_to_car_fuzzy(live, vin, FW_VERSIONS) == set()

  def test_body_ecus_from_another_platform_do_not_veto_the_engine(self):
    # a transmission or ABS listed only under another platform (shared hardware logged on one
    # model, or a repair part) leaves the engine's word standing
    for ecu, addr in ((Ecu.transmission, 0x7e1), (Ecu.abs, 0x760)):
      other = next(v for p, ecus in FW_VERSIONS.items() if p != CAR.MAZDA_CX9_2021
                   for v in ecus.get((ecu, addr, None), [])
                   if v not in FW_VERSIONS[CAR.MAZDA_CX9_2021].get((ecu, addr, None), []))
      live = {(0x7e0, None): {CX9_2021_ENGINE}, (addr, None): {other}}
      assert match_fw_to_car_fuzzy(live, VIN_UNKNOWN, FW_VERSIONS) == {str(CAR.MAZDA_CX9_2021)}, ecu

class TestMatchFwToCarVinFallback:
  """The EPS-swap scenario through the real matcher: the donor EPS breaks every
  exact match, unknown engine and ABS versions break generic fuzzy matching, and
  the VIN names the chassis. With no usable VIN (none, malformed, or an export VIN,
  which never decodes) an engine unique to one platform names it."""

  def test_swapped_eps_matches_the_chassis_by_vin(self):
    stock_trans = FW_VERSIONS[CAR.MAZDA_6][(Ecu.transmission, 0x7e1, None)][0]
    swapped = swap_fw(trans=stock_trans)
    exact_match, matches = match_fw_to_car(swapped, make_vin('JM1', 'GL', 'L'))
    assert not exact_match
    assert matches == {str(CAR.MAZDA_6)}
    # no VIN and an unknown engine: nothing names it
    assert match_fw_to_car(swapped, VIN_UNKNOWN)[1] == set()

  def test_stock_fw_set_still_exact_matches(self):
    stock = [car_fw(ecu, addr, versions[0]) for (ecu, addr, _), versions in FW_VERSIONS[CAR.MAZDA_CX9_2021].items()]
    exact_match, matches = match_fw_to_car(stock, make_vin('JM3', 'TC', 'M'))
    assert exact_match
    assert matches == {str(CAR.MAZDA_CX9_2021)}

  @pytest.mark.parametrize("ecu", [None, *OTHER_PART_FW])
  def test_reported_ke_exact_matches_on_its_body_ecus(self, ecu):
    # the 2016.5 report: the engine and transmission alone exact-match the chassis, whatever
    # camera, radar, EPS or ABS the car carries. The swap firmware stays under MAZDA_CX5_2022
    changed = {ecu: OTHER_PART_FW[ecu]} if ecu else {}
    exact_match, matches = match_fw_to_car(report_fw(KE_REPORT, changed), make_vin('JM3', 'KE', 'G'))
    assert exact_match
    assert matches == {str(CAR.MAZDA_CX5_KE)}

  @pytest.mark.parametrize("vin", [VIN_UNKNOWN, '00000000000000000'])
  def test_reported_atenza_exact_matches_without_a_vin(self, vin):
    # a JDM car reports a chassis number, not a VIN: the diesel engine and transmission name the GJ,
    # and the retrofitted parts the report also carries are ignored
    exact_match, matches = match_fw_to_car(report_fw(ATENZA_REPORT), vin)
    assert exact_match
    assert matches == {str(CAR.MAZDA_6_GJ)}

  @pytest.mark.parametrize("ecu", list(OTHER_PART_FW))
  def test_atenza_exact_matches_whatever_parts_are_fitted(self, ecu):
    exact_match, matches = match_fw_to_car(report_fw(ATENZA_REPORT, {ecu: OTHER_PART_FW[ecu]}), VIN_UNKNOWN)
    assert exact_match
    assert matches == {str(CAR.MAZDA_6_GJ)}

  @pytest.mark.parametrize("vin", [VIN_UNKNOWN, OCEANIA_VIN])
  def test_atenza_dealer_updated_transmission_falls_back_to_the_engine(self, vin):
    exact_match, matches = match_fw_to_car(report_fw(ATENZA_REPORT, {Ecu.transmission: UNKNOWN_TRANS_FW}), vin)
    assert not exact_match
    assert matches == {str(CAR.MAZDA_6_GJ)}

  @pytest.mark.parametrize("vin", [VIN_UNKNOWN, OCEANIA_VIN])
  @pytest.mark.parametrize("eps", [UNKNOWN_EPS_FW, DONOR_EPS_FW])
  def test_atenza_engine_alone_names_it_without_a_vin(self, vin, eps):
    # the JDM case the engine fallback exists for: no VIN, the transmission and ABS dealer-updated,
    # so only the SHBT engine is known. It names the GJ whatever EPS is fitted
    engine = FW_VERSIONS[CAR.MAZDA_6_GJ][(Ecu.engine, 0x7e0, None)][0]
    exact_match, matches = match_fw_to_car(swap_fw(eps=eps, engine=engine), vin)
    assert not exact_match
    assert matches == {str(CAR.MAZDA_6_GJ)}

  def test_gj_model_year_names_the_gj_platform(self):
    # the 2016 GJ by VIN; the 2017 GL stays the MAZDA_6
    assert match_fw_to_car_fuzzy({}, make_vin('JM1', 'GJ', 'G'), FW_VERSIONS) == {str(CAR.MAZDA_6_GJ)}
    assert match_fw_to_car_fuzzy({}, make_vin('JM1', 'GL', 'H'), FW_VERSIONS) == {str(CAR.MAZDA_6)}

  def test_ke_names_by_vin_through_a_donor_eps(self):
    # a KE with dealer-updated body ECUs still names by VIN through the swap; the
    # donor EPS is the one ECU the database knows
    donor_eps = FW_VERSIONS[CAR.MAZDA_CX5_2022][(Ecu.eps, 0x730, None)][0]
    exact_match, matches = match_fw_to_car(swap_fw(eps=donor_eps), make_vin('JM3', 'KE', 'G'))
    assert not exact_match
    assert matches == {str(CAR.MAZDA_CX5_KE)}

  @pytest.mark.parametrize("vin", [OCEANIA_VIN, make_vin('JM0', 'TC', 'A')])
  def test_oceania_eps_swap_matches_on_the_engine_behind_the_donor_eps(self, vin):
    # the reported car: Oceania VIN (never decodes), donor EPS, and chassis ECUs
    # unknown to the North American database: the engine names the chassis
    exact_match, matches = match_fw_to_car(swap_fw(engine=CX9_2021_ENGINE), vin)
    assert not exact_match
    assert matches == {str(CAR.MAZDA_CX9_2021)}

  @pytest.mark.parametrize("vin", [OCEANIA_VIN, VIN_UNKNOWN])
  def test_engine_matches_with_an_unlisted_eps(self, vin):
    # same car on its own (or a reflashed) EPS, with or without a VIN: the EPS plays no part
    exact_match, matches = match_fw_to_car(swap_fw(eps=UNKNOWN_EPS_FW, engine=CX9_2021_ENGINE), vin)
    assert not exact_match
    assert matches == {str(CAR.MAZDA_CX9_2021)}

  def test_oceania_eps_swap_with_two_known_ecus_fuzzy_matches(self):
    # same car once its transmission firmware is in the database: two uniquely
    # matching non-EPS ECUs is upstream's own fuzzy bar, no VIN needed
    trans = FW_VERSIONS[CAR.MAZDA_CX9_2021][(Ecu.transmission, 0x7e1, None)][0]
    exact_match, matches = match_fw_to_car(swap_fw(engine=CX9_2021_ENGINE, trans=trans), OCEANIA_VIN)
    assert not exact_match
    assert matches == {str(CAR.MAZDA_CX9_2021)}

  def test_unknown_wmi_with_one_known_ecu_stays_unmatched(self):
    # a WMI outside the table (7MM, CX-50) with a Mazda 3 engine calibration and
    # nothing else recognized: the VIN says unsupported model, so no platform
    engine = FW_VERSIONS[CAR.MAZDA_3][(Ecu.engine, 0x7e0, None)][0]
    fw = [car_fw(Ecu.engine, 0x7e0, engine), car_fw(Ecu.abs, 0x760, UNKNOWN_ABS_FW),
          car_fw(Ecu.transmission, 0x7e1, UNKNOWN_TRANS_FW)]
    assert match_fw_to_car(fw, make_vin('7MM', 'VA', 'P'))[1] == set()
    # with no usable VIN the same engine names its platform
    for vin in (VIN_UNKNOWN, 'JM3KF2L50NI000042', make_vin('JM0', 'TC', 'A')):
      assert match_fw_to_car(fw, vin)[1] == {str(CAR.MAZDA_3)}, vin


class TestRetrofitPlatforms:
  @pytest.mark.parametrize("platform", sorted(RETROFIT_PLATFORMS))
  def test_fingerprint_lists_only_the_engine_and_transmission(self, platform):
    # any other ECU on a retrofit body may be a donor part: it identifies the donor, not the car
    ecus = {ecu for ecu, _, _ in FW_VERSIONS[platform]}
    assert ecus <= RETROFIT_BODY_ECUS, f"{platform} lists {sorted(ecus - RETROFIT_BODY_ECUS)}"
    assert ecus == RETROFIT_BODY_ECUS, f"{platform} needs both its engine and transmission"
