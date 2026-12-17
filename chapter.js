// Preserve chapter and section identifiers from the separate technical notes.
const chapter = new URL(document.getElementById('chapter').href);
if (location.hash.length > 1) chapter.hash += '-' + location.hash.slice(1);
location.replace(chapter.href);
