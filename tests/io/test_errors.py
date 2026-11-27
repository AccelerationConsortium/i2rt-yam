"""Unit tests for io/_errors.py (docs/dev/TEST_PLAN.md section 2).

The io layer's contract is that every failure it raises descends from
``YamError`` (API_BRIEF.md hard rule 4: no bare i2rt exceptions escape). The
feature layer and its ``except YamError`` boundaries rely on that single root.
"""

import inspect

import pytest

from unitelabs.i2rt_yam.io import _errors
from unitelabs.i2rt_yam.io._errors import YamError


def _all_error_classes() -> list[type[Exception]]:
    return [
        obj
        for _, obj in inspect.getmembers(_errors, inspect.isclass)
        if issubclass(obj, Exception) and obj.__module__ == _errors.__name__
    ]


def test_module_defines_error_classes():
    """Guard the discovery helper itself: an import-path change must not make the suite vacuously green."""
    assert len(_all_error_classes()) >= 2


@pytest.mark.parametrize("error_class", _all_error_classes(), ids=lambda cls: cls.__name__)
def test_every_error_descends_from_yam_error(error_class):
    assert issubclass(error_class, YamError)


@pytest.mark.parametrize("error_class", _all_error_classes(), ids=lambda cls: cls.__name__)
def test_errors_are_catchable_as_yam_error(error_class):
    """The except-boundary contract, exercised at runtime rather than by subclass introspection."""
    message = "contract check"
    with pytest.raises(YamError):
        raise error_class(message)


def test_yam_error_is_the_root_not_a_leaked_i2rt_type():
    """YamError derives from Exception directly; the hierarchy does not smuggle in RuntimeError semantics.

    i2rt signals failures with bare RuntimeError/ValueError/assert. If YamError
    ever subclassed one of those, `except RuntimeError` in calling code would
    silently swallow typed connector errors.
    """
    assert YamError.__bases__ == (Exception,)


@pytest.mark.parametrize("error_class", _all_error_classes(), ids=lambda cls: cls.__name__)
def test_errors_are_documented(error_class):
    """Each error's docstring becomes its SiLA defined-error description; it must exist."""
    assert error_class.__doc__, f"{error_class.__name__} has no docstring"
