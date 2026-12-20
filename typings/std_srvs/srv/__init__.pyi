"""Type declarations for ``std_srvs.srv``."""

class Trigger:
    class Request:
        def __init__(self, **kwargs: object) -> None: ...

    class Response:
        success: bool
        message: str
        def __init__(self, **kwargs: object) -> None: ...
