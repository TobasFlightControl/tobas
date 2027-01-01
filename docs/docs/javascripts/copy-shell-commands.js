document$.subscribe(() => {
  for (const code of document.querySelectorAll(".language-console code")) {
    // Material uses data-copy for the clipboard while keeping the prompt visible.
    code.setAttribute("data-copy", code.textContent.replace(/^\$ /gm, ""));
  }
});
