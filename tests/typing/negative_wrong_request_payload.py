from senior_contracts.mapping import MapCalibratePayload, MapCreateBody

body = MapCreateBody(name="Map", expected_generation=0)
payload = MapCalibratePayload(operation_id="op", body=body)  # expect: arg-type
