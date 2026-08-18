"""Entry point for ``python -m unitelabs.i2rt_yam``."""

import asyncio

from unitelabs.cdk import run

from . import create_app


async def main() -> None:
    """
    Run the connector application.

    Passes an empty mapping rather than nothing: ``run`` only resolves the
    connector config when it is handed a dict or a ``ConnectorBaseConfig``, so
    ``run(create_app)`` alone would inject ``config=None``.
    """
    await run(create_app, config={})


if __name__ == "__main__":
    asyncio.run(main())
