"""Generate GitHub Actions build matrices based on changed repository files."""

import json
import os
import shutil
import subprocess
from pathlib import Path

MIN_PATH_DEPTH = 2


def get_changed_files() -> list[str]:
    """Get list of changed files via git diff based on GitHub event context."""
    event_name = os.getenv("GITHUB_EVENT_NAME", "")
    if event_name == "workflow_dispatch":
        return ["*"]

    git_executable = shutil.which("git")
    if not git_executable:
        return ["*"]

    base = os.getenv("BASE_SHA", "")
    head = os.getenv("HEAD_SHA", "HEAD")

    # Fallback to previous commit if base SHA is missing or zeroed
    if not base or set(base) == {"0"}:
        base = "HEAD~1"

    try:
        output = subprocess.check_output(  # noqa: S603
            [git_executable, "diff", "--name-only", base, head],
            stderr=subprocess.DEVNULL,
            text=True,
        )
        return [line.strip() for line in output.splitlines() if line.strip()]
    except subprocess.CalledProcessError:
        return ["*"]


def find_matching_configs(folder: str, components: set[str]) -> set[str]:
    """Find YAML files in folder that reference any of the given components."""
    matched = set()
    base_path = Path(folder)
    if not base_path.exists():
        return matched

    for yaml_file in base_path.glob("*.yaml"):
        content = yaml_file.read_text(encoding="utf-8", errors="ignore")
        for comp in components:
            # Match either by filename or component usage inside YAML
            if comp in yaml_file.stem or f"{comp}:" in content or f"- {comp}" in content:
                matched.add(yaml_file.name)
                break
    return matched


def main() -> None:
    """Determine affected tests and examples and write matrices to GITHUB_OUTPUT."""
    changed_files = get_changed_files()
    all_tests = {p.name for p in Path("tests").glob("*.yaml")} if Path("tests").exists() else set()
    all_examples = {p.name for p in Path("examples").glob("*.yaml")} if Path("examples").exists() else set()

    build_all = False
    changed_components = set()
    selected_tests = set()
    selected_examples = set()

    for file_path in changed_files:
        if file_path == "*":
            build_all = True
            break

        p = Path(file_path)
        parts = p.parts

        # Trigger full build on workflow or shared test files changes
        if file_path == ".github/workflows/build.yaml" or (
            len(parts) > MIN_PATH_DEPTH and parts[0] in ("tests", "examples") and parts[1] == "common"
        ):
            build_all = True
            break

        # Component source changed: components/<name>/...
        if len(parts) >= MIN_PATH_DEPTH and parts[0] == "components":
            changed_components.add(parts[1])

        # Specific test changed: tests/<file>.yaml
        elif len(parts) == MIN_PATH_DEPTH and parts[0] == "tests" and p.suffix == ".yaml":
            selected_tests.add(p.name)

        # Specific example changed: examples/<file>.yaml
        elif len(parts) == MIN_PATH_DEPTH and parts[0] == "examples" and p.suffix == ".yaml":
            selected_examples.add(p.name)

    if build_all:
        selected_tests = all_tests
        selected_examples = all_examples
    elif changed_components:
        selected_tests.update(find_matching_configs("tests", changed_components))
        selected_examples.update(find_matching_configs("examples", changed_components))

    # Ensure only existing files are included
    final_tests = sorted(selected_tests & all_tests)
    final_examples = sorted(selected_examples & all_examples)

    github_output = os.getenv("GITHUB_OUTPUT")
    if github_output:
        with Path(github_output).open("a", encoding="utf-8") as f:
            f.write(f"tests={json.dumps(final_tests)}\n")
            f.write(f"has_tests={'true' if final_tests else 'false'}\n")
            f.write(f"examples={json.dumps(final_examples)}\n")
            f.write(f"has_examples={'true' if final_examples else 'false'}\n")


if __name__ == "__main__":
    main()
