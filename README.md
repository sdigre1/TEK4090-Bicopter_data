# BiCopter

Experiment data for the BiCopter project.

## Folder structure

| Folder | Contents |
|---|---|
| `ARX_model_data/` | Data used for, or produced by, ARX model identification |
| `Input_data - u/` | Input signals (u) applied in the experiments |

When you add a new kind of data, give it its own folder and add a line to this table.

## Adding data

- **One file per experiment run.** Use names that sort well and say what the file is, for example `2026-12-16_step_input_run01.csv`.
- **Write down the conditions.** For each run, record the date, setup, parameters and anything unusual. Put this in a short `.md` or `.txt` file next to the data, or in a `notes` column.
- **Never change raw data after it is committed.** Save processed or cleaned versions as new files, for example in a `processed/` folder.
- **File size.** GitHub rejects files over 100 MB and warns about files over 50 MB. If a file is that big, ask before committing it so we can switch it to Git LFS.

## Working with the repository

First time only, download a copy:

```bash
git clone https://github.com/sdigre1/TEK4030-Bicopter_data.git
```

Each time you start working, fetch everyone else's changes:

```bash
git pull
```

To share new data:

```bash
git add <files or folder>
git commit -m "Add step-response runs from 2026-12-16"
git push
```

If `git push` is rejected because someone else pushed first, run `git pull` and then `git push` again.
