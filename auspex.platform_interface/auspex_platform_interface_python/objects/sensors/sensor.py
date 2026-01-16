class Sensor:
    """Base sensor interface."""

    async def attach(self) -> None:
        raise NotImplementedError
