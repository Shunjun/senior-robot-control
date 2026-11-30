from senior_contracts.wire import MapCatalogReply, MapSelectionPayload

selection = MapSelectionPayload(map_ref=None, generation=0, state="none")
reply = MapCatalogReply(  # expect: call-arg
    robot_id="r",
    entries=[],
    selection=selection,
    runtime_available=False,
    phase="idle",
)
