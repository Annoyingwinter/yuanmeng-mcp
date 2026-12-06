"""Strict stderr-only logging configuration for stdio MCP transport."""

from __future__ import annotations

import logging
import sys

LOGGER_NAME = "yuanmeng_mcp"
_LOG_FORMAT = "%(asctime)s [%(levelname)s] %(name)s: %(message)s"


def configure_stderr_logging(level: str = "INFO") -> logging.Logger:
    """Configure package logging to write strictly to ``sys.stderr``.

    Repeated calls reuse the existing ``StreamHandler`` rather than adding
    duplicates, and rebind its stream to the current ``sys.stderr`` so tests
    or callers redirecting ``sys.stderr`` always capture output without leaking
    any bytes onto ``sys.stdout``.
    """
    numeric_level = getattr(logging, level.upper(), logging.INFO)
    logger = logging.getLogger(LOGGER_NAME)
    logger.setLevel(numeric_level)
    logger.propagate = False

    formatter = logging.Formatter(_LOG_FORMAT)
    stream_handler: logging.StreamHandler | None = None
    for handler in list(logger.handlers):
        if isinstance(handler, logging.StreamHandler) and stream_handler is None:
            stream_handler = handler
        else:
            logger.removeHandler(handler)

    if stream_handler is None:
        stream_handler = logging.StreamHandler(sys.stderr)
        logger.addHandler(stream_handler)
    else:
        stream_handler.setStream(sys.stderr)

    stream_handler.setLevel(numeric_level)
    stream_handler.setFormatter(formatter)
    return logger
