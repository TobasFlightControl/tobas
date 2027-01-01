# Documentation Guideline

Use these guidelines when writing or editing Tobas documentation.
See [README.md](./README.md) for documentation setup, preview, and deployment.

## Content and Structure

- Use `docs/ja` as the source language for user-guide pages in this directory.
- Keep maintainer instructions, including this guideline, outside the published user guide.
- Start each page with one level-one heading and use subsequent heading levels in order.
- Use descriptive headings without bold markup; the theme already styles headings.
- State the purpose and prerequisites before the steps that depend on them.
- Present procedures in execution order using numbered lists when helpful.
- Include the expected result when readers need it to check that a step succeeded.
- Keep commands, package names, paths, and ROS distribution names consistent with the current branch.
- When adding or moving a user-guide page, update `nav` in `mkdocs.yaml` and any affected links.

## Text and Formatting

- Write clear, direct sentences and keep one sentence per source line where practical.
- Use `，` and `．` for Japanese prose, matching the existing guide.
- Put spaces between Japanese text and Latin letters or numbers, as enforced by pre-commit.
- Use inline code for commands, paths, package names, environment variables, and literal values.
- Use the exact labels shown in the application when describing controls.
- Leave a blank line around headings, lists, and fenced code blocks.
- Use lists for steps or parallel items and tables for values readers need to compare.

## Links and Images

- Use relative Markdown links for other documentation pages and local assets.
- Give links descriptive text so readers can tell what they open.
- Store user-guide images under `docs/assets` and use paths relative to the page.
- Add descriptive alternative text to images and keep screenshots consistent with the instructions.

## Code Blocks

Give each fenced code block a language matching its contents.
Distinguish terminal commands from script contents, configuration files, and output.

### Terminal Commands

Use `console` for commands that readers should run in a terminal.
Start each command with `$ ` (a dollar sign followed by a space):

```console
$ source /opt/ros/lyrical/setup.bash
$ ros2 topic list
```

Use `$ ` consistently, including commands run with `sudo` or on a remote machine.
Describe the machine or user in the surrounding text instead of adding a hostname to the prompt.
For commands spanning multiple lines, put `$ ` only before the first line and
indent continuation lines as needed:

```console
$ ros2 topic echo /example \
    --once
```

On the built documentation site, the copy button removes the leading `$ ` from
each line in a `console` block. The displayed prompts remain visible, and shell
variables such as `$HOME` and command substitutions such as `$(pwd)` are preserved.
Only `console` blocks receive prompt removal. Other code blocks are copied as written.

### Scripts and Configuration Files

Use `bash` for script contents, without prompt symbols:

```bash
#!/usr/bin/env bash
source /opt/ros/lyrical/setup.bash
ros2 topic list
```

Use the appropriate language for configuration and source files, such as `yaml`,
`ini`, `xml`, `python`, or `cpp`. Use `text` when no language applies.
Keep these examples suitable for copying into the file being described.

### Command Output

Put command output in a separate `text` block:

```text
/parameter_events
/rosout
```

Output inside a `console` block would also be copied; the copy button only removes `$ ` prompts.

## Validation

- Run `pre-commit run --files <changed-files>` from the repository root.
- Build the documentation with `mkdocs build` from this directory using the environment described in [README.md](./README.md#setup).
- Preview affected pages and check headings, links, image paths, code highlighting, and layout.
- For terminal examples, check that the copy button returns commands without `$ ` prompts and preserves variables and continuation lines.
