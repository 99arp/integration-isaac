class BaseSpawner:
    """Base interface for object spawners."""

    async def spawn(self, ctx):
        raise NotImplementedError

    async def cleanup(self, ctx):
        return self.clear(ctx)

    def clear(self, ctx):
        return None
