# MkDocs Tutorial

MkDocs is a simple, open-source static site generator designed explicitly for building project documentation sites. Pages are formatted in-database in Markdown and automatically converted into a clean and searchable HTML website. The goal in context of RTSA-2 is to have .md documentation on for systems within their respectives folders, as well as within MkDocs for a centralized location to access information.

## Markdown

As stated previously, Markdown is the primary formatting language used to build site pages within MkDocs. Similar to the method various other .md files are built, formatting should follow the styles used in this language. 

Refer to the following [Github Reference](https://github.com/adam-p/markdown-here/wiki/markdown-cheatsheet) or [External Reference](https://www.markdownguide.org/cheat-sheet/) as cheat sheets for formatting with markdown.

## Layout, Formatting   

## Adding Pages

Pages are added within `2025-Racing-the-Sun-Autonomously/docs/mkdocs/docs` (or, relative to mkdocs.md, from `./mkdocs/docs/`). Please refer to other completed pages if confused on styles/formatting nuances. 

## Starting MkDocs Server - Testing
MkDocs has a built-in local command-line interface method for testing modifications made to documentation. To start,
in terminal/CLI (accessed via `Ctrl + \` in VSCode). Ensure that your path in the terminal matches `{home_dir}\2025-Racing-the-Sun-Autonomously\docs\mkdocs`, which can be navigated to using `cd {directory name}`. Run the following CLI command:

```
python -m mkdocs serve -f .\mkdocs\mkdocs.yml
```

To view the site, navigate to [http://127.0.0.1:8000/](http://127.0.0.1:8000/) in a web browser. From this point onwards, modifications made to markdown files in `2025-Racing-the-Sun-Autonomously/docs/mkdocs/docs` will be automatically updated on the site as they are saved.

To shut down the server, either kill the original terminal or use the combination `Ctrl + C` to perform a keyboard interrupt.

###### Primarily based off of documentation found on [MkDocs' Official Documentation](https://www.mkdocs.org/)