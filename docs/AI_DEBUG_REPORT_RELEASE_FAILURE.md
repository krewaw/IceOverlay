# AI Debug Report — IceOverlay GitHub Actions Release Failure

## Repository and failing run
- Repository: https://github.com/krewaw/IceOverlay
- Workflow: `.github/workflows/build.yml`
- Workflow run: https://github.com/krewaw/IceOverlay/actions/runs/51297434605
- Run ID: `51297434605`
- Triggered by tag: `v2.1`
- Checked-out tag commit: `0679cabe3e2ef562c9f576b9200c4eac195c77e7`

## Confirmed root cause
The failure is **not** in compilation, tests, SDK download, ZIP creation, or asset upload.

The `package-release` job successfully:
1. Downloaded both platform binaries (`win.xpl` and `lin.xpl`).
2. Packaged them with the plugin resources into `IceOverlay-v2.1.zip`.
3. Uploaded the ZIP to the GitHub Release.
4. Removed the temporary standalone `.xpl` release assets.
5. Published the release by clearing its draft state.

It then executed:

```bash
gh release edit "$TAG" --latest
```

GitHub rejected that operation with the exact response:

```text
HTTP 422: Validation Failed
Latest release cannot be draft or prerelease.
```

The release was still marked as a prerelease (`prerelease: true`). GitHub therefore refused to designate it as the latest stable release. This is the confirmed reason the job exited with code 1.

## Jobs and results
- `unit-tests`: success
- `prepare-release`: success
- Windows plugin build: success
- Linux plugin build: success
- `package-release`: failure, only at the final Latest-release operation

## Workflow correction applied
The workflow now distinguishes stable version tags from development tags:

- Tags without a hyphen, such as `v2.1`: publish as a normal release, explicitly clear the prerelease flag, then mark as Latest.
- Tags containing a hyphen, such as `v2.1-dev`: publish as a prerelease and do **not** attempt to mark it as Latest.

The relevant corrected shell logic is:

```bash
gh release edit "$TAG" --draft=false

if [[ "$TAG" == *-* ]]; then
  gh release edit "$TAG" --prerelease
  echo "Published $TAG as a prerelease; skipping the Latest flag."
else
  gh release edit "$TAG" --prerelease=false
  gh release edit "$TAG" --latest
fi
```

## Required verification
After this workflow change is present in the commit/tag used by a run, verify:

1. A stable tag such as `v2.2` completes all jobs and ends with `draft=false`, `prerelease=false`, and `make_latest=true`.
2. A development tag such as `v2.2-dev` completes all jobs and ends with `draft=false`, `prerelease=true`; the workflow must not call `--latest`.
3. The ZIP contains both `IceOverlay/64/win.xpl` and `IceOverlay/64/lin.xpl`, plus `textures`, `profiles`, `README.md`, and `LICENSE`.
4. The temporary standalone `.xpl` assets are removed only after the ZIP has been uploaded successfully.

## Important scope note
The failed run was triggered from tag `v2.1`, so GitHub Actions executed the workflow file stored in that tag's commit. Updating `main` does not retroactively change the workflow embedded in an existing tag. A new tag created from the corrected commit (or another run whose checked-out ref contains the correction) is required to validate the fix. Do not rewrite or force-move the existing `v2.1` tag merely to test this change.
