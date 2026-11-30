from senior_contracts.mapping import MapCatalogData, MapSelectionPayload
from senior_contracts.responses import SettingsGetSuccess

catalog = MapCatalogData(
    robot_id="r",
    entries=[],
    selection=MapSelectionPayload(map_ref=None, generation=0, state="none"),
    runtime_available=False,
    phase="idle",
)
reply = SettingsGetSuccess(request_type="settings.get", ok=True, data=catalog)  # expect: arg-type
