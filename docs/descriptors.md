The JSON description of each table layout.

A descriptor lists every field of one layout, so a tool in another language can read and write the table without this crate. The files are in the `descriptors` folder of the repository, one per layout, at `descriptors/<model>/<major>.<minor>.json`. [`ALL`] holds the same files as text for a Rust host, oldest layout first, and [`CURRENT`] is the file of the layout this crate describes.

# What a descriptor holds

| Key | Value |
|---|---|
| `format` | The version of this file format, [`FORMAT`], which is 2. |
| `model`, `class`, `model_number` | The model name, the name of its class and the number the `model_number` register reports. |
| `firmware_major`, `firmware_minor` | The layout. |
| `table_size` | The size of the table in bytes. |
| `generator` | The command that wrote the file. |
| `fields` | Every field, in address order. |

A field has a `name`, its `addr`, its `width` in bytes, its `access` (`ro` or `rw`) and its `kind`. The kind is `uint`, `int`, `bool`, `enum` or `bytes`. Every array is `bytes`, whatever its elements are. A field with a rule against a fixed bound has `min`, `max` or both. A rule against another field is not in the descriptor. An `enum` field has `variants`, each with a `name` and a `value`. Two fields are enums in this crate and integers in the 0.2 file. `fault_code` takes the values of [`FaultCode`](crate::table::telemetry::FaultCode), and `baud_rate_idx` takes the values of [`BaudRate`](crate::baud::BaudRate). A field that holds a set of flags is a `uint` with `flags`, each with a `name` and the `mask` of its bits. A reader that does not know the key can skip it and read the field as a number.

# Picking a descriptor

A host reads `model_number` and `firmware_version` from the identity block, which is at the same address in every layout. It unpacks the version with [`unpack_version`](crate::version::unpack_version) and takes the descriptor of that model with the same major. While the major is 0 it takes the descriptor with the servo's exact minor. From major 1 on it takes the one with the largest minor that is not above the servo's, because an older descriptor of the same major is a valid subset. A host that knows only the layout of this crate takes [`CURRENT`] and checks that the servo's version names that layout.

# Writing a descriptor

The `table-export` binary, behind the crate's `export` feature, writes the file of the layout this crate describes:

```sh
cargo run --features export --bin table-export -- descriptors
```

A file is not changed once a newer layout exists. CI runs the tool and fails when the file differs from the one checked in. It also fails when an older file changes or when the table changes under the same version, and from major 1 on when a change to the table does not come with the version bump the layout rules ask for.
