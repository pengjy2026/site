// 覆盖Material默认搜索，实现全字符包含匹配
document.addEventListener('DOMContentLoaded', () => {
  // 1. 隐藏默认搜索结果容器
  const defaultSearchResults = document.querySelector('.md-search-results');
  if (defaultSearchResults) defaultSearchResults.style.display = 'none';

  // 2. 新建自定义搜索结果容器（匹配Material样式）
  const customResults = document.createElement('div');
  customResults.className = 'md-search-results md-search-results--active';
  customResults.style.display = 'none';
  customResults.innerHTML = '<div class="md-search-result__meta"></div><ul class="md-search-result__list"></ul>';
  defaultSearchResults?.parentNode?.appendChild(customResults);

  // 3. 预加载所有页面文本（构建本地索引）
  let allPages = [];
  const loadAllPages = async () => {
    // 获取所有页面链接（从导航/侧边栏）
    const links = Array.from(document.querySelectorAll('a[href^="/"]')).map(a => a.href);
    // 去重并过滤非文档链接
    const uniqueLinks = [...new Set(links)].filter(link => link.endsWith('.html') || !link.includes('.'));
    
    for (const link of uniqueLinks) {
      try {
        const res = await fetch(link);
        const html = await res.text();
        // 提取页面标题和正文（去除HTML标签）
        const parser = new DOMParser();
        const doc = parser.parseFromString(html, 'text/html');
        const title = doc.querySelector('h1')?.textContent || link.split('/').pop() || 'Untitled';
        const content = doc.querySelector('.md-content')?.textContent || '';
        // 存储页面信息（标题+正文+链接）
        allPages.push({
          title: title.trim(),
          content: content.toLowerCase().trim(),
          url: link.replace(window.location.origin, '')
        });
      } catch (e) {
        console.log('加载页面失败:', link, e);
      }
    }
  };

  // 4. 初始化搜索逻辑
  const searchInput = document.querySelector('input[type="search"]');
  if (searchInput) {
    // 预加载所有页面（页面加载完成后执行）
    loadAllPages();

    // 监听搜索输入
    searchInput.addEventListener('input', (e) => {
      const keyword = e.target.value.trim().toLowerCase();
      const resultList = customResults.querySelector('.md-search-result__list');
      const resultMeta = customResults.querySelector('.md-search-result__meta');

      // 清空结果
      resultList.innerHTML = '';
      customResults.style.display = 'none';

      if (keyword.length < 1) return;

      // 全量匹配：包含关键词的页面（任意位置）
      const matches = allPages.filter(page => 
        page.title.toLowerCase().includes(keyword) || page.content.includes(keyword)
      );

      // 渲染结果（匹配Material样式）
      if (matches.length > 0) {
        customResults.style.display = 'block';
        resultMeta.textContent = `${matches.length} 个结果`;
        matches.forEach(page => {
          const li = document.createElement('li');
          li.className = 'md-search-result__item';
          li.innerHTML = `
            <a href="${page.url}" class="md-search-result__link">
              <span class="md-search-result__title">${page.title}</span>
            </a>
          `;
          resultList.appendChild(li);
        });
      } else {
        resultMeta.textContent = '无匹配结果';
        customResults.style.display = 'block';
      }
    });

    // 显示/隐藏搜索结果
    searchInput.addEventListener('focus', () => {
      if (customResults.querySelector('.md-search-result__list').children.length > 0) {
        customResults.style.display = 'block';
      }
    });
    document.addEventListener('click', (e) => {
      if (!e.target.closest('.md-search')) {
        customResults.style.display = 'none';
      }
    });
  }
});