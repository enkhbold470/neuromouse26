// Shows the live GitHub star count next to every "Star" button.
// The count is cached for an hour so repeat visits don't use up
// GitHub's unauthenticated API limit (60 requests an hour per visitor).
(function () {
  var KEY = 'nm26-stars';
  var HOUR = 3600 * 1000;

  function show(n) {
    if (typeof n !== 'number' || n < 1) return;
    document.querySelectorAll('[data-stars]').forEach(function (el) {
      el.textContent = n.toLocaleString('en');
      el.hidden = false;
    });
  }

  try {
    var cached = JSON.parse(localStorage.getItem(KEY) || 'null');
    if (cached && Date.now() - cached.t < HOUR) return show(cached.n);
  } catch (e) { /* storage blocked: fetch instead */ }

  fetch('https://api.github.com/repos/enkhbold470/neuromouse26', {
    headers: { Accept: 'application/vnd.github+json' }
  })
    .then(function (r) { return r.ok ? r.json() : null; })
    .then(function (repo) {
      if (!repo) return;
      show(repo.stargazers_count);
      try { localStorage.setItem(KEY, JSON.stringify({ n: repo.stargazers_count, t: Date.now() })); } catch (e) {}
    })
    .catch(function () { /* offline or rate-limited: buttons still work */ });
})();
