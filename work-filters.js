function initializeWorkFilter(workSection) {
  const filter = workSection.querySelector(".work-filter");
  const options = filter.querySelector(".work-filter-options");
  const clearButton = filter.querySelector(".work-filter-clear");
  const count = filter.querySelector(".work-filter-count");
  const status = workSection.querySelector(".work-filter-status");

  // Read tags from the cards so the filter stays current when projects are edited.
  const projects = Array.from(workSection.querySelectorAll(".card"), (card) => ({
    card,
    tags: new Set(Array.from(card.querySelectorAll(".project-tags .project-tag"), (tag) => tag.textContent.trim())),
  }));
  const tags = [...new Set(projects.flatMap((project) => [...project.tags]))]
    .filter(Boolean)
    .sort((first, second) => first.localeCompare(second));

  for (const tag of tags) {
    const label = document.createElement("label");
    const checkbox = document.createElement("input");
    checkbox.type = "checkbox";
    checkbox.value = tag;
    label.append(checkbox, tag);
    options.append(label);
  }

  function updateProjects() {
    const selected = Array.from(options.querySelectorAll("input:checked"), (input) => input.value);
    let visible = 0;
    for (const {card, tags} of projects) {
      card.hidden = selected.length > 0 && !selected.some((tag) => tags.has(tag));
      visible += Number(!card.hidden);
    }
    count.hidden = selected.length === 0;
    count.textContent = selected.length;
    clearButton.disabled = selected.length === 0;
    status.textContent = selected.length > 0
      ? `Showing ${visible} of ${projects.length} projects.`
      : `Showing all ${projects.length} projects.`;
  }

  options.addEventListener("change", updateProjects);
  clearButton.addEventListener("click", () => {
    for (const input of options.querySelectorAll("input:checked")) {
      input.checked = false;
    }
    updateProjects();
    options.querySelector("input").focus();
  });
  filter.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && filter.open) {
      filter.open = false;
      filter.querySelector("summary").focus();
    }
  });

  filter.hidden = tags.length === 0;
}

document.querySelectorAll("[data-work-filter]").forEach(initializeWorkFilter);
