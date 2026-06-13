document.addEventListener('DOMContentLoaded', function () {
  setTimeout(() => {
    const searchInput = document.querySelector('input[type="search"]');
    if (!searchInput) return;

    let realResults = [];
    let allText = [];
    let fetched = false;

    async function fetchAllPages() {
      if (fetched) return;
      fetched = true;

      const pages = Array.from(
        document.querySelectorAll('.md-nav__link[href]')
      ).map(el => ({
        href: el.href,
        title: el.getAttribute('aria-label') || el.textContent.trim()
      }));

      const uniquePages = Array.from(
        new Map(pages.map(p => [p.href, p])).values()
      );

      const items = [];
      for (const page of uniquePages) {
        try {
          const res = await fetch(page.href);
          const text = await res.text();
          const parser = new DOMParser();
          const doc = parser.parseFromString(text, 'text/html');
          const content = (doc.querySelector('.md-content')?.textContent || '').toLowerCase();
          items.push({
            title: page.title,
            url: page.href,
            content: content
          });
        } catch (e) {}
      }
      allText = items;
    }

    function doSearch(keyword) {
      if (!keyword) {
        document.querySelectorAll('.md-search-result__item').forEach(i => i.style.display = '');
        return;
      }
      const q = keyword.toLowerCase();
      const matches = allText.filter(p => 
        p.title.toLowerCase().includes(q) || p.content.includes(q)
      );

      document.querySelectorAll('.md-search-result__item').forEach(i => i.style.display = 'none');
      const resultList = document.querySelector('.md-search-result__list');
      if (!resultList) return;

      resultList.innerHTML = '';
      matches.forEach(item => {
        const li = document.createElement('li');
        li.className = 'md-search-result__item';
        li.innerHTML = `
          <a href="${item.url}" class="md-search-result__link">
            <span class="md-search-result__title">${item.title}</span>
          </a>
        `;
        resultList.appendChild(li);
      });
    }

    searchInput.addEventListener('focus', fetchAllPages);
    searchInput.addEventListener('input', e => {
      fetchAllPages().then(() => doSearch(e.target.value));
    });
  }, 500);
});