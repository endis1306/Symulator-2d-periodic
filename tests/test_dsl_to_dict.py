import pytest

from DSL.dsl_to_dict import _get_parser, dsl_to_dict


def test_dsl_scientific_and_leading_dot_numbers() -> None:
    src = """
    world {
      a: 1e-5;
      b: 2E3;
      c: -.5;
      d: 42;
      e: -7;
    }
    """
    parsed = dsl_to_dict(src)
    assert isinstance(parsed["a"], float) and parsed["a"] == pytest.approx(1e-5)
    assert isinstance(parsed["b"], float) and parsed["b"] == pytest.approx(2000.0)
    assert isinstance(parsed["c"], float) and parsed["c"] == pytest.approx(-0.5)
    assert type(parsed["d"]) is int and parsed["d"] == 42
    assert type(parsed["e"]) is int and parsed["e"] == -7


def test_dsl_string_and_object_id_escape_decoding() -> None:
    src = r'''
    world {
      log_file: "dir\\out\n\"name\".jsonl";
      object "obj\"1\\a" {
        static: false;
      }
    }
    '''
    parsed = dsl_to_dict(src)
    assert parsed["log_file"] == 'dir\\out\n"name".jsonl'
    assert parsed["objects"][0]["id"] == 'obj"1\\a'


def test_dsl_boolean_word_boundary_allows_prefix_names() -> None:
    src = """
    world {
      false_alarm: 1;
      true_value: 2;
      flag_f: false;
      flag_t: true;
    }
    """
    parsed = dsl_to_dict(src)
    assert parsed["false_alarm"] == 1
    assert parsed["true_value"] == 2
    assert parsed["flag_f"] is False
    assert parsed["flag_t"] is True


def test_dsl_parser_is_cached_once() -> None:
    p1 = _get_parser()
    p2 = _get_parser()
    assert p1 is p2


def test_dsl_duplicate_key_raises_value_error() -> None:
    src = """
    world {
      delta_t: 0.01;
      delta_t: 0.02;
    }
    """
    with pytest.raises(ValueError, match="Zduplikowany klucz 'delta_t'"):
        dsl_to_dict(src)

    src_block = """
    world {
      object "a" {
        shape: circle(r=1.0);
        shape: circle(r=2.0);
      }
    }
    """
    with pytest.raises(ValueError, match="Zduplikowany klucz 'shape'"):
        dsl_to_dict(src_block)
